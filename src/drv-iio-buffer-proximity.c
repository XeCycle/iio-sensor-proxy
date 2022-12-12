/*
 * Copyright (c) 2022 Philipp Jungkamp <p.jungkamp@gmx.net>
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of the GNU General Public License version 3 as published by
 * the Free Software Foundation.
 */

#include "drivers.h"
#include "iio-buffer-utils.h"
#include "accel-mount-matrix.h"
#include "utils.h"

#include <fcntl.h>
#include <unistd.h>
#include <string.h>
#include <errno.h>

#define PROXIMITY_NEAR_LEVEL "PROXIMITY_NEAR_LEVEL"

#define PROXIMITY_WATER_MARK_LOW  0.9
#define PROXIMITY_WATER_MARK_HIGH 1.1

typedef struct {
	guint          timeout_id;

	GUdevDevice   *dev;
	const char    *dev_path;
	gint           near_level;
	gint           last_level;
	int            device_id;
	BufferDrvData *buffer_data;
} DrvData;

static int
process_scan (IIOSensorData data, SensorDevice *sensor_device)
{
	DrvData *drv_data = (DrvData *) sensor_device->priv;
	ProximityReadings readings;
	int i;
	int prox;
	gboolean present;
	gdouble scale;
	gdouble near_level = drv_data->near_level;

	if (data.read_size < 0) {
		g_warning ("Couldn't read from device '%s': %s", sensor_device->name, g_strerror (errno));
		return 0;
	}

	/* Rather than read everything:
	 * for (i = 0; i < data.read_size / drv_data->scan_size; i++)...
	 * Just read the last one */
	i = (data.read_size / drv_data->buffer_data->scan_size) - 1;
	if (i < 0) {
		g_debug ("Not enough data to read from '%s' (read_size: %d scan_size: %d)", sensor_device->name,
			 (int) data.read_size, drv_data->buffer_data->scan_size);
		return 0;
	}

	process_scan_1 (data.data + drv_data->buffer_data->scan_size*i, drv_data->buffer_data, "in_proximity", &prox, &scale, &present);

	near_level *=  (drv_data->last_level >= near_level) ? PROXIMITY_WATER_MARK_LOW : PROXIMITY_WATER_MARK_HIGH;
	readings.is_near = (prox >= near_level) ? PROXIMITY_NEAR_TRUE : PROXIMITY_NEAR_FALSE;
	g_debug ("Proximity read from IIO on '%s': %d/%f, near: %d", sensor_device->name, prox, near_level, readings.is_near);
	drv_data->last_level = prox;

	sensor_device->callback_func (sensor_device, (gpointer) &readings, sensor_device->user_data);

	return 1;
}

static void
prepare_output (SensorDevice *sensor_device,
		const char   *dev_dir_name,
		const char   *trigger_name)
{
	DrvData *drv_data = (DrvData *) sensor_device->priv;
	g_autoptr(IIOSensorData) data = NULL;
	g_auto(IioFd) fp = -1;

	int buf_len = 127;

	data = iio_sensor_data_new (drv_data->buffer_data->scan_size * buf_len);

	/* Attempt to open non blocking to access dev */
	fp = open (drv_data->dev_path, O_RDONLY | O_NONBLOCK);
	if (fp == -1) {
		if (!IS_TEST)
			g_warning ("Failed to open '%s' at %s: %s", sensor_device->name, drv_data->dev_path, g_strerror (errno));
		return;
	}

	/* Actually read the data */
	data->read_size = read (fp, data->data, buf_len * drv_data->buffer_data->scan_size);
	if (data->read_size == -1 && errno == EAGAIN) {
		g_debug ("No new data available on '%s'", sensor_device->name);
		return;
	}

	process_scan (*data, sensor_device);
}

static char *
get_trigger_name (GUdevDevice *device)
{
	GList *devices, *l;
	GUdevClient *client;
	gboolean has_trigger = FALSE;
	char *trigger_name;
	const gchar * const subsystems[] = { "iio", NULL };

	client = g_udev_client_new (subsystems);
	devices = g_udev_client_query_by_subsystem (client, "iio");

	/* Find the associated trigger */
	trigger_name = g_strdup_printf ("prox-dev%s", g_udev_device_get_number (device));
	for (l = devices; l != NULL; l = l->next) {
		GUdevDevice *dev = l->data;

		if (g_strcmp0 (trigger_name, g_udev_device_get_sysfs_attr (dev, "name")) == 0) {
			g_debug ("Found associated trigger at %s", g_udev_device_get_sysfs_path (dev));
			has_trigger = TRUE;
			break;
		}
	}

	g_list_free_full (devices, g_object_unref);
	g_clear_object (&client);

	if (has_trigger)
		return trigger_name;

	g_warning ("Could not find trigger name associated with %s",
		   g_udev_device_get_sysfs_path (device));
	g_free (trigger_name);
	return NULL;
}


static gboolean
read_proximity (gpointer user_data)
{
	SensorDevice *sensor_device = user_data;
	DrvData *drv_data = (DrvData *) sensor_device->priv;

	prepare_output (sensor_device, drv_data->buffer_data->dev_dir_name, drv_data->buffer_data->trigger_name);

	return G_SOURCE_CONTINUE;
}

static gboolean
iio_buffer_proximity_discover (GUdevDevice *device)
{
	return drv_check_udev_sensor_type (device, "iio-buffer-proximity", "IIO buffer proximity sensor");
}

static void
iio_buffer_proximity_set_polling (SensorDevice *sensor_device,
			      gboolean state)
{
	DrvData *drv_data = (DrvData *) sensor_device->priv;

	if (drv_data->timeout_id > 0 && state)
		return;
	if (drv_data->timeout_id == 0 && !state)
		return;

	if (drv_data->timeout_id) {
		g_source_remove (drv_data->timeout_id);
		drv_data->timeout_id = 0;
	}

	if (state) {
		drv_data->timeout_id = g_timeout_add (700, read_proximity, sensor_device);
		g_source_set_name_by_id (drv_data->timeout_id, "[iio_buffer_proximity_set_polling] read_proximity");
	}
}

static gint
get_near_level (GUdevDevice *device)
{
	gint near_level;

	near_level = g_udev_device_get_property_as_int (device, PROXIMITY_NEAR_LEVEL);
	if (!near_level)
		near_level = g_udev_device_get_sysfs_attr_as_int (device, "in_proximity_nearlevel");

	if (!near_level) {
		g_warning ("Found proximity sensor but no " PROXIMITY_NEAR_LEVEL " udev property");
		g_warning ("See https://gitlab.freedesktop.org/hadess/iio-sensor-proxy/blob/master/README.md");
		return 0;
	}

	g_debug ("Near level: %d", near_level);
	return near_level;
}

static SensorDevice *
iio_buffer_proximity_open (GUdevDevice *device)
{
	SensorDevice *sensor_device;
	DrvData *drv_data;
	g_autofree char *trigger_name = NULL;
	BufferDrvData *buffer_data;
	int near_level;

	/* Get the trigger name, and build the channels from that */
	trigger_name = get_trigger_name (device);
	if (!trigger_name)
		return NULL;

	buffer_data = buffer_drv_data_new (device, trigger_name);
	if (!buffer_data)
		return NULL;

	near_level = get_near_level (device);
	if (!near_level)
		return NULL;

	sensor_device = g_new0 (SensorDevice, 1);
	sensor_device->name = g_strdup (g_udev_device_get_property (device, "NAME"));
	if (!sensor_device->name)
		sensor_device->name = g_strdup (g_udev_device_get_name (device));
	sensor_device->priv = g_new0 (DrvData, 1);
	drv_data = (DrvData *) sensor_device->priv;
	drv_data->buffer_data = buffer_data;
	drv_data->dev = g_object_ref (device);
	drv_data->dev_path = get_device_file (device);
	drv_data->near_level = near_level;

	return sensor_device;
}

static void
iio_buffer_proximity_close (SensorDevice *sensor_device)
{
	DrvData *drv_data = (DrvData *) sensor_device->priv;

	g_clear_pointer (&drv_data->buffer_data, buffer_drv_data_free);
	g_clear_object (&drv_data->dev);
	g_clear_pointer (&sensor_device->priv, g_free);
	g_free (sensor_device);
}

SensorDriver iio_buffer_proximity = {
	.driver_name = "IIO Buffer proximity sensor",
	.type = DRIVER_TYPE_PROXIMITY,

	.discover = iio_buffer_proximity_discover,
	.open = iio_buffer_proximity_open,
	.set_polling = iio_buffer_proximity_set_polling,
	.close = iio_buffer_proximity_close,
};
