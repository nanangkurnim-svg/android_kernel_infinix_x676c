// SPDX-License-Identifier: GPL-2.0
/*
 * SK Hynix HI1631Q 16MP Front Camera Sensor Driver for Infinix X676C (MT6789)
 * Register tables and mode timings extracted verbatim from stock X676C BSP.
 */
#include <linux/videodev2.h>
#include <linux/i2c.h>
#include <linux/platform_device.h>
#include <linux/delay.h>
#include <linux/cdev.h>
#include <linux/uaccess.h>
#include <linux/fs.h>
#include <linux/atomic.h>
#include <linux/types.h>

#include "kd_camera_typedef.h"
#include "kd_imgsensor.h"
#include "kd_imgsensor_define.h"
#include "kd_imgsensor_errcode.h"

#include "hi1631qmipiraw_Sensor.h"
#include "hi1631q_tables.h"

#define PFX "hi1631q_camera_sensor"
#define LOG_INF(format, args...) pr_debug(PFX "[%s] " format, __func__, ##args)

static DEFINE_SPINLOCK(imgsensor_drv_lock);

static struct imgsensor_info_struct imgsensor_info = {
	.sensor_id = HI1631Q_SENSOR_ID,
	.checksum_value = 0x55e2a82f,

	.pre = {
		.pclk = 640000000,
		.linelength = 5696,
		.framelength = 3745,
		.startx = 0,
		.starty = 0,
		.grabwindow_width = 2320,
		.grabwindow_height = 1744,
		.mipi_data_lp2hs_settle_dc = 85,
		.mipi_pixel_rate = 292800000,
		.max_framerate = 300,
	},
	.cap = {
		.pclk = 640000000,
		.linelength = 5696,
		.framelength = 3745,
		.startx = 0,
		.starty = 0,
		.grabwindow_width = 4640,
		.grabwindow_height = 3488,
		.mipi_data_lp2hs_settle_dc = 85,
		.mipi_pixel_rate = 585600000,
		.max_framerate = 300,
	},
	.cap1 = {
		.pclk = 640000000,
		.linelength = 5696,
		.framelength = 7490,
		.startx = 0,
		.starty = 0,
		.grabwindow_width = 4640,
		.grabwindow_height = 3488,
		.mipi_data_lp2hs_settle_dc = 85,
		.mipi_pixel_rate = 292800000,
		.max_framerate = 150,
	},
	.normal_video = {
		.pclk = 640000000,
		.linelength = 5696,
		.framelength = 3745,
		.startx = 0,
		.starty = 0,
		.grabwindow_width = 2320,
		.grabwindow_height = 1744,
		.mipi_data_lp2hs_settle_dc = 85,
		.mipi_pixel_rate = 292800000,
		.max_framerate = 300,
	},
	.hs_video = {
		.pclk = 640000000,
		.linelength = 5696,
		.framelength = 936,
		.startx = 0,
		.starty = 0,
		.grabwindow_width = 1280,
		.grabwindow_height = 720,
		.mipi_data_lp2hs_settle_dc = 85,
		.mipi_pixel_rate = 528774400,
		.max_framerate = 1200,
	},
	.slim_video = {
		.pclk = 640000000,
		.linelength = 5696,
		.framelength = 936,
		.startx = 0,
		.starty = 0,
		.grabwindow_width = 1280,
		.grabwindow_height = 720,
		.mipi_data_lp2hs_settle_dc = 85,
		.mipi_pixel_rate = 264387200,
		.max_framerate = 1200,
	},
	.custom1 = {
		.pclk = 640000000,
		.linelength = 5696,
		.framelength = 3745,
		.startx = 0,
		.starty = 0,
		.grabwindow_width = 2320,
		.grabwindow_height = 1744,
		.mipi_data_lp2hs_settle_dc = 85,
		.mipi_pixel_rate = 292800000,
		.max_framerate = 300,
	},
	.custom2 = {
		.pclk = 640000000,
		.linelength = 5696,
		.framelength = 3745,
		.startx = 0,
		.starty = 0,
		.grabwindow_width = 2320,
		.grabwindow_height = 1744,
		.mipi_data_lp2hs_settle_dc = 85,
		.mipi_pixel_rate = 292800000,
		.max_framerate = 300,
	},
	.custom3 = {
		.pclk = 640000000,
		.linelength = 5696,
		.framelength = 3745,
		.startx = 0,
		.starty = 0,
		.grabwindow_width = 4640,
		.grabwindow_height = 3488,
		.mipi_data_lp2hs_settle_dc = 85,
		.mipi_pixel_rate = 585600000,
		.max_framerate = 300,
	},

	.margin = 4,
	.min_shutter = 4,
	.min_gain = 64,
	.max_gain = 1024,
	.min_gain_iso = 100,
	.gain_step = 4,
	.gain_type = 3,
	.max_frame_length = 0xFFFF,
	.ae_shut_delay_frame = 0,
	.ae_sensor_gain_delay_frame = 0,
	.ae_ispGain_delay_frame = 2,
	.ihdr_support = 0,
	.ihdr_le_firstline = 0,
	.sensor_mode_num = 8,

	.cap_delay_frame = 2,
	.pre_delay_frame = 2,
	.video_delay_frame = 2,
	.hs_video_delay_frame = 2,
	.slim_video_delay_frame = 2,
	.custom1_delay_frame = 2,
	.custom2_delay_frame = 2,
	.custom3_delay_frame = 2,

	.isp_driving_current = ISP_DRIVING_4MA,
	.sensor_interface_type = SENSOR_INTERFACE_TYPE_MIPI,
	.mipi_sensor_type = MIPI_OPHY_NCSI2,
	.mipi_settle_delay_mode = MIPI_SETTLEDELAY_AUTO,
	.sensor_output_dataformat = SENSOR_OUTPUT_FORMAT_RAW_Gr,
	.mclk = 24,
	.mipi_lane_num = SENSOR_MIPI_4_LANE,
	.i2c_addr_table = {0x40, 0x42, 0xff},
	.i2c_speed = 400,
};

static struct imgsensor_struct imgsensor = {
	.mirror = IMAGE_NORMAL,
	.sensor_mode = IMGSENSOR_MODE_INIT,
	.shutter = 0x0100,
	.gain = 0x0040,
	.dummy_pixel = 0,
	.dummy_line = 0,
	.current_fps = 300,
	.autoflicker_en = KAL_FALSE,
	.test_pattern = KAL_FALSE,
	.current_scenario_id = MSDK_SCENARIO_ID_CAMERA_PREVIEW,
	.ihdr_en = 0,
	.i2c_write_id = 0x40,
};

static struct SENSOR_WINSIZE_INFO_STRUCT imgsensor_winsize_info[8] = {
	{ 4672, 3512, 0,    8, 4672, 3496, 2336, 1748,   8, 2, 2320, 1744, 0, 0, 2320, 1744 }, /* Preview */
	{ 4672, 3512, 0,   10, 4672, 3492, 4672, 3492,  16, 2, 4640, 3488, 0, 0, 4640, 3488 }, /* Capture */
	{ 4672, 3512, 0,    8, 4672, 3496, 2336, 1748,   8, 2, 2320, 1744, 0, 0, 2320, 1744 }, /* Video */
	{ 4672, 3512, 0, 1032, 4672, 1448, 2336,  724, 528, 2, 1280,  720, 0, 0, 1280,  720 }, /* HS Video */
	{ 4672, 3512, 0, 1032, 4672, 1448, 2336,  724, 528, 2, 1280,  720, 0, 0, 1280,  720 }, /* Slim Video */
	{ 4672, 3512, 0,    8, 4672, 3496, 2336, 1748,   8, 2, 2320, 1744, 0, 0, 2320, 1744 }, /* Custom1 */
	{ 4672, 3512, 0,    8, 4672, 3496, 2336, 1748,   8, 2, 2320, 1744, 0, 0, 2320, 1744 }, /* Custom2 */
	{ 4672, 3512, 0,   10, 4672, 3492, 4672, 3492,  16, 2, 4640, 3488, 0, 0, 4640, 3488 }, /* Custom3 */
};

static kal_uint16 read_cmos_sensor_8(kal_uint16 addr)
{
	kal_uint16 get_byte = 0;
	char pusendcmd[2] = {(char)(addr >> 8), (char)(addr & 0xFF)};

	iReadRegI2CTiming(pusendcmd, 2, (u8 *)&get_byte, 1,
			  imgsensor.i2c_write_id, imgsensor_info.i2c_speed);
	return get_byte;
}

static void write_cmos_sensor_8(kal_uint16 addr, kal_uint8 para)
{
	char pusendcmd[3] = {
		(char)(addr >> 8), (char)(addr & 0xFF), (char)(para & 0xFF)
	};
	iWriteRegI2CTiming(pusendcmd, 3, imgsensor.i2c_write_id,
			   imgsensor_info.i2c_speed);
}

static void write_cmos_sensor_16(kal_uint16 addr, kal_uint16 para)
{
	char pusendcmd[4] = {
		(char)(addr >> 8), (char)(addr & 0xFF),
		(char)(para >> 8), (char)(para & 0xFF)
	};
	iWriteRegI2CTiming(pusendcmd, 4, imgsensor.i2c_write_id,
			   imgsensor_info.i2c_speed);
}

#define I2C_BUFFER_LEN 1020
static void hi1631q_table_write_cmos_sensor(kal_uint16 *para, kal_uint32 len)
{
	char puSendCmd[I2C_BUFFER_LEN];
	kal_uint32 tosend = 0, idx = 0;
	kal_uint16 addr, data;

	while (idx + 1 < len) {
		if (tosend + 4 > I2C_BUFFER_LEN) {
			iBurstWriteReg_multi(puSendCmd, tosend,
					     imgsensor.i2c_write_id, 4,
					     imgsensor_info.i2c_speed);
			tosend = 0;
		}
		addr = para[idx];
		puSendCmd[tosend++] = (char)(addr >> 8);
		puSendCmd[tosend++] = (char)(addr & 0xFF);
		data = para[idx + 1];
		puSendCmd[tosend++] = (char)(data >> 8);
		puSendCmd[tosend++] = (char)(data & 0xFF);
		idx += 2;

		if ((I2C_BUFFER_LEN - tosend) < 4 || idx + 1 >= len) {
			iBurstWriteReg_multi(puSendCmd, tosend,
					     imgsensor.i2c_write_id, 4,
					     imgsensor_info.i2c_speed);
			tosend = 0;
		}
	}
}

static void set_dummy(void)
{
	write_cmos_sensor_16(0x020e, imgsensor.frame_length);
}

static void set_max_framerate(UINT16 framerate, kal_bool min_framelength_en)
{
	kal_uint32 frame_length;

	if (framerate == 0 || imgsensor.line_length == 0)
		return;
	frame_length = imgsensor.pclk / framerate * 10 / imgsensor.line_length;

	spin_lock(&imgsensor_drv_lock);
	imgsensor.frame_length = (frame_length > imgsensor.min_frame_length) ?
				 frame_length : imgsensor.min_frame_length;
	imgsensor.dummy_line = imgsensor.frame_length - imgsensor.min_frame_length;
	if (imgsensor.frame_length > imgsensor_info.max_frame_length) {
		imgsensor.frame_length = imgsensor_info.max_frame_length;
		imgsensor.dummy_line = imgsensor.frame_length - imgsensor.min_frame_length;
	}
	if (min_framelength_en)
		imgsensor.min_frame_length = imgsensor.frame_length;
	spin_unlock(&imgsensor_drv_lock);
	set_dummy();
}

static void write_shutter(kal_uint32 shutter)
{
	kal_uint16 realtime_fps = 0;

	spin_lock(&imgsensor_drv_lock);
	if (shutter > imgsensor.min_frame_length - imgsensor_info.margin)
		imgsensor.frame_length = shutter + imgsensor_info.margin;
	else
		imgsensor.frame_length = imgsensor.min_frame_length;
	if (imgsensor.frame_length > imgsensor_info.max_frame_length)
		imgsensor.frame_length = imgsensor_info.max_frame_length;
	spin_unlock(&imgsensor_drv_lock);

	shutter = (shutter < imgsensor_info.min_shutter) ?
		  imgsensor_info.min_shutter : shutter;
	shutter = (shutter > (imgsensor_info.max_frame_length - imgsensor_info.margin)) ?
		  (imgsensor_info.max_frame_length - imgsensor_info.margin) : shutter;

	if (imgsensor.autoflicker_en && imgsensor.line_length && imgsensor.frame_length) {
		realtime_fps = imgsensor.pclk / imgsensor.line_length * 10 /
			       imgsensor.frame_length;
		if (realtime_fps >= 297 && realtime_fps <= 305)
			set_max_framerate(296, 0);
		else if (realtime_fps >= 147 && realtime_fps <= 150)
			set_max_framerate(146, 0);
		else
			write_cmos_sensor_16(0x020e, imgsensor.frame_length);
	} else {
		write_cmos_sensor_16(0x020e, imgsensor.frame_length);
	}

	write_cmos_sensor_8(0x020d, (shutter >> 16) & 0xFF);
	write_cmos_sensor_16(0x020a, shutter & 0xFFFF);
}

static void set_shutter(kal_uint32 shutter)
{
	unsigned long flags;

	spin_lock_irqsave(&imgsensor_drv_lock, flags);
	imgsensor.shutter = shutter;
	spin_unlock_irqrestore(&imgsensor_drv_lock, flags);
	write_shutter(shutter);
}

static kal_uint16 set_gain(kal_uint16 gain)
{
	kal_uint16 reg_gain;

	if (gain < BASEGAIN)
		gain = BASEGAIN;
	else if (gain > 16 * BASEGAIN)
		gain = 16 * BASEGAIN;

	reg_gain = (gain / 4) - 16;
	spin_lock(&imgsensor_drv_lock);
	imgsensor.gain = reg_gain;
	spin_unlock(&imgsensor_drv_lock);

	write_cmos_sensor_8(0x0213, reg_gain & 0xFF);
	return gain;
}

static kal_uint32 streaming_control(kal_bool enable)
{
	if (enable)
		write_cmos_sensor_16(0x0b00, 0x0100);
	else
		write_cmos_sensor_16(0x0b00, 0x0000);
	mdelay(10);
	return ERROR_NONE;
}

static kal_uint32 return_sensor_id(void)
{
	return ((read_cmos_sensor_8(0x0716) << 8) | read_cmos_sensor_8(0x0717));
}

static kal_uint32 get_imgsensor_id(UINT32 *sensor_id)
{
	kal_uint8 i = 0, retry = 2;

	while (i < ARRAY_SIZE(imgsensor_info.i2c_addr_table) &&
	       imgsensor_info.i2c_addr_table[i] != 0xff) {
		spin_lock(&imgsensor_drv_lock);
		imgsensor.i2c_write_id = imgsensor_info.i2c_addr_table[i];
		spin_unlock(&imgsensor_drv_lock);
		do {
			*sensor_id = return_sensor_id();
			if (*sensor_id == imgsensor_info.sensor_id) {
				pr_info("hi1631q: i2c write id: 0x%x, sensor id: 0x%x\n",
					imgsensor.i2c_write_id, *sensor_id);
				return ERROR_NONE;
			}
			retry--;
		} while (retry > 0);
		i++;
		retry = 2;
	}

	*sensor_id = 0xFFFFFFFF;
	return ERROR_SENSOR_CONNECT_FAIL;
}

static kal_uint32 open(void)
{
	kal_uint8 i = 0, retry = 2;
	kal_uint32 sensor_id = 0;

	while (i < ARRAY_SIZE(imgsensor_info.i2c_addr_table) &&
	       imgsensor_info.i2c_addr_table[i] != 0xff) {
		spin_lock(&imgsensor_drv_lock);
		imgsensor.i2c_write_id = imgsensor_info.i2c_addr_table[i];
		spin_unlock(&imgsensor_drv_lock);
		do {
			sensor_id = return_sensor_id();
			if (sensor_id == imgsensor_info.sensor_id)
				break;
			retry--;
		} while (retry > 0);
		i++;
		if (sensor_id == imgsensor_info.sensor_id)
			break;
		retry = 2;
	}
	if (imgsensor_info.sensor_id != sensor_id)
		return ERROR_SENSOR_CONNECT_FAIL;

	hi1631q_table_write_cmos_sensor(addr_data_pair_init_hi1631q,
		sizeof(addr_data_pair_init_hi1631q) / sizeof(kal_uint16));

	spin_lock(&imgsensor_drv_lock);
	imgsensor.autoflicker_en = KAL_FALSE;
	imgsensor.sensor_mode = IMGSENSOR_MODE_INIT;
	imgsensor.pclk = imgsensor_info.pre.pclk;
	imgsensor.frame_length = imgsensor_info.pre.framelength;
	imgsensor.line_length = imgsensor_info.pre.linelength;
	imgsensor.min_frame_length = imgsensor_info.pre.framelength;
	imgsensor.dummy_pixel = 0;
	imgsensor.dummy_line = 0;
	imgsensor.ihdr_en = 0;
	imgsensor.test_pattern = KAL_FALSE;
	imgsensor.current_fps = imgsensor_info.pre.max_framerate;
	spin_unlock(&imgsensor_drv_lock);
	return ERROR_NONE;
}

static kal_uint32 close(void)
{
	return ERROR_NONE;
}

static void apply_mode(enum IMGSENSOR_MODE mode,
		       const struct imgsensor_mode_struct *m,
		       kal_uint16 *tbl, kal_uint32 len)
{
	spin_lock(&imgsensor_drv_lock);
	imgsensor.sensor_mode = mode;
	imgsensor.pclk = m->pclk;
	imgsensor.line_length = m->linelength;
	imgsensor.frame_length = m->framelength;
	imgsensor.min_frame_length = m->framelength;
	imgsensor.autoflicker_en = KAL_FALSE;
	spin_unlock(&imgsensor_drv_lock);
	hi1631q_table_write_cmos_sensor(tbl, len);
}

static kal_uint32 get_resolution(
	MSDK_SENSOR_RESOLUTION_INFO_STRUCT *sensor_resolution)
{
	sensor_resolution->SensorFullWidth = imgsensor_info.cap.grabwindow_width;
	sensor_resolution->SensorFullHeight = imgsensor_info.cap.grabwindow_height;
	sensor_resolution->SensorPreviewWidth = imgsensor_info.pre.grabwindow_width;
	sensor_resolution->SensorPreviewHeight = imgsensor_info.pre.grabwindow_height;
	sensor_resolution->SensorVideoWidth = imgsensor_info.normal_video.grabwindow_width;
	sensor_resolution->SensorVideoHeight = imgsensor_info.normal_video.grabwindow_height;
	sensor_resolution->SensorHighSpeedVideoWidth = imgsensor_info.hs_video.grabwindow_width;
	sensor_resolution->SensorHighSpeedVideoHeight = imgsensor_info.hs_video.grabwindow_height;
	sensor_resolution->SensorSlimVideoWidth = imgsensor_info.slim_video.grabwindow_width;
	sensor_resolution->SensorSlimVideoHeight = imgsensor_info.slim_video.grabwindow_height;
	sensor_resolution->SensorCustom1Width = imgsensor_info.custom1.grabwindow_width;
	sensor_resolution->SensorCustom1Height = imgsensor_info.custom1.grabwindow_height;
	sensor_resolution->SensorCustom2Width = imgsensor_info.custom2.grabwindow_width;
	sensor_resolution->SensorCustom2Height = imgsensor_info.custom2.grabwindow_height;
	sensor_resolution->SensorCustom3Width = imgsensor_info.custom3.grabwindow_width;
	sensor_resolution->SensorCustom3Height = imgsensor_info.custom3.grabwindow_height;
	return ERROR_NONE;
}

static kal_uint32 get_info(enum MSDK_SCENARIO_ID_ENUM scenario_id,
			   MSDK_SENSOR_INFO_STRUCT *sensor_info,
			   MSDK_SENSOR_CONFIG_STRUCT *sensor_config_data)
{
	sensor_info->SensorClockPolarity = SENSOR_CLOCK_POLARITY_LOW;
	sensor_info->SensorClockFallingPolarity = SENSOR_CLOCK_POLARITY_LOW;
	sensor_info->SensorHsyncPolarity = SENSOR_CLOCK_POLARITY_LOW;
	sensor_info->SensorVsyncPolarity = SENSOR_CLOCK_POLARITY_LOW;
	sensor_info->SensorInterruptDelayLines = 4;
	sensor_info->SensorResetActiveHigh = FALSE;
	sensor_info->SensorResetDelayCount = 5;

	sensor_info->SensroInterfaceType = imgsensor_info.sensor_interface_type;
	sensor_info->MIPIsensorType = imgsensor_info.mipi_sensor_type;
	sensor_info->SettleDelayMode = imgsensor_info.mipi_settle_delay_mode;
	sensor_info->SensorOutputDataFormat = imgsensor_info.sensor_output_dataformat;

	sensor_info->CaptureDelayFrame = imgsensor_info.cap_delay_frame;
	sensor_info->PreviewDelayFrame = imgsensor_info.pre_delay_frame;
	sensor_info->VideoDelayFrame = imgsensor_info.video_delay_frame;
	sensor_info->HighSpeedVideoDelayFrame = imgsensor_info.hs_video_delay_frame;
	sensor_info->SlimVideoDelayFrame = imgsensor_info.slim_video_delay_frame;
	sensor_info->Custom1DelayFrame = imgsensor_info.custom1_delay_frame;
	sensor_info->Custom2DelayFrame = imgsensor_info.custom2_delay_frame;
	sensor_info->Custom3DelayFrame = imgsensor_info.custom3_delay_frame;

	sensor_info->SensorMasterClockSwitch = 0;
	sensor_info->SensorDrivingCurrent = imgsensor_info.isp_driving_current;
	sensor_info->AEShutDelayFrame = imgsensor_info.ae_shut_delay_frame;
	sensor_info->AESensorGainDelayFrame = imgsensor_info.ae_sensor_gain_delay_frame;
	sensor_info->AEISPGainDelayFrame = imgsensor_info.ae_ispGain_delay_frame;
	sensor_info->IHDR_Support = imgsensor_info.ihdr_support;
	sensor_info->IHDR_LE_FirstLine = imgsensor_info.ihdr_le_firstline;
	sensor_info->SensorModeNum = imgsensor_info.sensor_mode_num;
	sensor_info->SensorMIPILaneNumber = imgsensor_info.mipi_lane_num;
	sensor_info->SensorClockFreq = imgsensor_info.mclk;
	sensor_info->SensorClockDividCount = 3;
	sensor_info->SensorClockRisingCount = 0;
	sensor_info->SensorClockFallingCount = 2;
	sensor_info->SensorPixelClockCount = 3;
	sensor_info->SensorDataLatchCount = 2;
	sensor_info->MIPIDataLowPwr2HighSpeedTermDelayCount = 0;
	sensor_info->MIPICLKLowPwr2HighSpeedTermDelayCount = 0;
	sensor_info->SensorWidthSampling = 0;
	sensor_info->SensorHightSampling = 0;
	sensor_info->SensorPacketECCOrder = 1;
	sensor_info->SensorGrabStartX = 0;
	sensor_info->SensorGrabStartY = 0;
	return ERROR_NONE;
}

static kal_uint32 control(enum MSDK_SCENARIO_ID_ENUM scenario_id,
			  MSDK_SENSOR_EXPOSURE_WINDOW_STRUCT *image_window,
			  MSDK_SENSOR_CONFIG_STRUCT *sensor_config_data)
{
	spin_lock(&imgsensor_drv_lock);
	imgsensor.current_scenario_id = scenario_id;
	spin_unlock(&imgsensor_drv_lock);

	switch (scenario_id) {
	case MSDK_SCENARIO_ID_CAMERA_CAPTURE_JPEG:
		if (imgsensor.current_fps == imgsensor_info.cap1.max_framerate)
			apply_mode(IMGSENSOR_MODE_CAPTURE, &imgsensor_info.cap1,
				   addr_data_pair_capture_15fps_hi1631q,
				   ARRAY_SIZE(addr_data_pair_capture_15fps_hi1631q));
		else
			apply_mode(IMGSENSOR_MODE_CAPTURE, &imgsensor_info.cap,
				   addr_data_pair_capture_30fps_hi1631q,
				   ARRAY_SIZE(addr_data_pair_capture_30fps_hi1631q));
		break;
	case MSDK_SCENARIO_ID_VIDEO_PREVIEW:
		apply_mode(IMGSENSOR_MODE_VIDEO, &imgsensor_info.normal_video,
			   addr_data_pair_video_hi1631q,
			   ARRAY_SIZE(addr_data_pair_video_hi1631q));
		break;
	case MSDK_SCENARIO_ID_HIGH_SPEED_VIDEO:
		apply_mode(IMGSENSOR_MODE_HIGH_SPEED_VIDEO, &imgsensor_info.hs_video,
			   addr_data_pair_hs_video_hi1631q,
			   ARRAY_SIZE(addr_data_pair_hs_video_hi1631q));
		break;
	case MSDK_SCENARIO_ID_SLIM_VIDEO:
		apply_mode(IMGSENSOR_MODE_SLIM_VIDEO, &imgsensor_info.slim_video,
			   addr_data_pair_slim_video_hi1631q,
			   ARRAY_SIZE(addr_data_pair_slim_video_hi1631q));
		break;
	case MSDK_SCENARIO_ID_CUSTOM1:
		apply_mode(IMGSENSOR_MODE_CUSTOM1, &imgsensor_info.custom1,
			   addr_data_pair_custom1_hi1631q,
			   ARRAY_SIZE(addr_data_pair_custom1_hi1631q));
		break;
	case MSDK_SCENARIO_ID_CUSTOM2:
		apply_mode(IMGSENSOR_MODE_CUSTOM2, &imgsensor_info.custom2,
			   addr_data_pair_custom2_hi1631q,
			   ARRAY_SIZE(addr_data_pair_custom2_hi1631q));
		break;
	case MSDK_SCENARIO_ID_CUSTOM3:
		apply_mode(IMGSENSOR_MODE_CUSTOM3, &imgsensor_info.custom3,
			   addr_data_pair_custom3_hi1631q,
			   ARRAY_SIZE(addr_data_pair_custom3_hi1631q));
		break;
	case MSDK_SCENARIO_ID_CAMERA_PREVIEW:
	default:
		apply_mode(IMGSENSOR_MODE_PREVIEW, &imgsensor_info.pre,
			   addr_data_pair_preview_hi1631q,
			   ARRAY_SIZE(addr_data_pair_preview_hi1631q));
		break;
	}
	return ERROR_NONE;
}

static const struct imgsensor_mode_struct *get_mode_info(u32 scenario_id)
{
	switch (scenario_id) {
	case MSDK_SCENARIO_ID_CAMERA_CAPTURE_JPEG: return &imgsensor_info.cap;
	case MSDK_SCENARIO_ID_VIDEO_PREVIEW:       return &imgsensor_info.normal_video;
	case MSDK_SCENARIO_ID_HIGH_SPEED_VIDEO:    return &imgsensor_info.hs_video;
	case MSDK_SCENARIO_ID_SLIM_VIDEO:          return &imgsensor_info.slim_video;
	case MSDK_SCENARIO_ID_CUSTOM1:             return &imgsensor_info.custom1;
	case MSDK_SCENARIO_ID_CUSTOM2:             return &imgsensor_info.custom2;
	case MSDK_SCENARIO_ID_CUSTOM3:             return &imgsensor_info.custom3;
	default:                                   return &imgsensor_info.pre;
	}
}

static kal_uint32 set_max_framerate_by_scenario(
	enum MSDK_SCENARIO_ID_ENUM scenario_id, MUINT32 framerate)
{
	const struct imgsensor_mode_struct *m = get_mode_info(scenario_id);
	kal_uint32 frame_length;

	if (framerate == 0)
		return ERROR_NONE;
	frame_length = m->pclk / framerate * 10 / m->linelength;
	spin_lock(&imgsensor_drv_lock);
	imgsensor.dummy_line = (frame_length > m->framelength) ?
			       (frame_length - m->framelength) : 0;
	imgsensor.frame_length = m->framelength + imgsensor.dummy_line;
	imgsensor.min_frame_length = imgsensor.frame_length;
	spin_unlock(&imgsensor_drv_lock);
	if (imgsensor.frame_length > imgsensor.shutter)
		set_dummy();
	return ERROR_NONE;
}

static kal_uint32 feature_control(MSDK_SENSOR_FEATURE_ENUM feature_id,
				  UINT8 *feature_para,
				  UINT32 *feature_para_len)
{
	UINT16 *feature_return_para_16 = (UINT16 *)feature_para;
	UINT16 *feature_data_16 = (UINT16 *)feature_para;
	UINT32 *feature_return_para_32 = (UINT32 *)feature_para;
	UINT32 *feature_data_32 = (UINT32 *)feature_para;
	unsigned long long *feature_data = (unsigned long long *)feature_para;
	struct SENSOR_WINSIZE_INFO_STRUCT *wininfo;
	const struct imgsensor_mode_struct *m;

	switch (feature_id) {
	case SENSOR_FEATURE_GET_GAIN_RANGE_BY_SCENARIO:
		*(feature_data + 1) = imgsensor_info.min_gain;
		*(feature_data + 2) = imgsensor_info.max_gain;
		break;
	case SENSOR_FEATURE_GET_BASE_GAIN_ISO_AND_STEP:
		*(feature_data + 0) = imgsensor_info.min_gain_iso;
		*(feature_data + 1) = imgsensor_info.gain_step;
		*(feature_data + 2) = imgsensor_info.gain_type;
		break;
	case SENSOR_FEATURE_GET_MIN_SHUTTER_BY_SCENARIO:
		*(feature_data + 1) = imgsensor_info.min_shutter;
		break;
	case SENSOR_FEATURE_GET_PIXEL_CLOCK_FREQ_BY_SCENARIO:
		m = get_mode_info((u32)*feature_data);
		*(MUINT32 *)(uintptr_t)(*(feature_data + 1)) = m->pclk;
		break;
	case SENSOR_FEATURE_GET_PERIOD_BY_SCENARIO:
		m = get_mode_info((u32)*feature_data);
		*(MUINT32 *)(uintptr_t)(*(feature_data + 1)) =
			(m->framelength << 16) + m->linelength;
		break;
	case SENSOR_FEATURE_GET_PERIOD:
		*feature_return_para_16++ = imgsensor.line_length;
		*feature_return_para_16 = imgsensor.frame_length;
		*feature_para_len = 4;
		break;
	case SENSOR_FEATURE_GET_PIXEL_CLOCK_FREQ:
		*feature_return_para_32 = imgsensor.pclk;
		*feature_para_len = 4;
		break;
	case SENSOR_FEATURE_SET_ESHUTTER:
		set_shutter((kal_uint32)*feature_data);
		break;
	case SENSOR_FEATURE_SET_GAIN:
		set_gain((UINT16)*feature_data);
		break;
	case SENSOR_FEATURE_SET_VIDEO_MODE:
		if (*feature_data != 0) {
			spin_lock(&imgsensor_drv_lock);
			imgsensor.current_fps = (kal_uint16)(*feature_data * 10);
			spin_unlock(&imgsensor_drv_lock);
			set_max_framerate(imgsensor.current_fps, 0);
		}
		break;
	case SENSOR_FEATURE_CHECK_SENSOR_ID:
		get_imgsensor_id(feature_return_para_32);
		break;
	case SENSOR_FEATURE_SET_AUTO_FLICKER_MODE:
		spin_lock(&imgsensor_drv_lock);
		imgsensor.autoflicker_en = (*feature_data_16) ? KAL_TRUE : KAL_FALSE;
		spin_unlock(&imgsensor_drv_lock);
		break;
	case SENSOR_FEATURE_SET_MAX_FRAME_RATE_BY_SCENARIO:
		set_max_framerate_by_scenario(
			(enum MSDK_SCENARIO_ID_ENUM)*feature_data,
			*(feature_data + 1));
		break;
	case SENSOR_FEATURE_GET_DEFAULT_FRAME_RATE_BY_SCENARIO:
		m = get_mode_info((u32)*feature_data);
		*(MUINT32 *)(uintptr_t)(*(feature_data + 1)) = m->max_framerate;
		break;
	case SENSOR_FEATURE_GET_CROP_INFO:
		wininfo = (struct SENSOR_WINSIZE_INFO_STRUCT *)(uintptr_t)(*(feature_data + 1));
		if (!wininfo)
			break;
		switch (*feature_data_32) {
		case MSDK_SCENARIO_ID_CAMERA_CAPTURE_JPEG:
			memcpy(wininfo, &imgsensor_winsize_info[1], sizeof(*wininfo)); break;
		case MSDK_SCENARIO_ID_VIDEO_PREVIEW:
			memcpy(wininfo, &imgsensor_winsize_info[2], sizeof(*wininfo)); break;
		case MSDK_SCENARIO_ID_HIGH_SPEED_VIDEO:
			memcpy(wininfo, &imgsensor_winsize_info[3], sizeof(*wininfo)); break;
		case MSDK_SCENARIO_ID_SLIM_VIDEO:
			memcpy(wininfo, &imgsensor_winsize_info[4], sizeof(*wininfo)); break;
		case MSDK_SCENARIO_ID_CUSTOM1:
			memcpy(wininfo, &imgsensor_winsize_info[5], sizeof(*wininfo)); break;
		case MSDK_SCENARIO_ID_CUSTOM2:
			memcpy(wininfo, &imgsensor_winsize_info[6], sizeof(*wininfo)); break;
		case MSDK_SCENARIO_ID_CUSTOM3:
			memcpy(wininfo, &imgsensor_winsize_info[7], sizeof(*wininfo)); break;
		default:
			memcpy(wininfo, &imgsensor_winsize_info[0], sizeof(*wininfo)); break;
		}
		break;
	case SENSOR_FEATURE_GET_MIPI_PIXEL_RATE:
		m = get_mode_info((u32)*feature_data);
		*(MUINT32 *)(uintptr_t)(*(feature_data + 1)) = m->mipi_pixel_rate;
		break;
	case SENSOR_FEATURE_SET_STREAMING_SUSPEND:
		streaming_control(KAL_FALSE);
		break;
	case SENSOR_FEATURE_SET_STREAMING_RESUME:
		if (*feature_data != 0)
			set_shutter((kal_uint32)*feature_data);
		streaming_control(KAL_TRUE);
		break;
	case SENSOR_FEATURE_GET_PIXEL_RATE:
		m = get_mode_info((u32)*feature_data);
		*(MUINT32 *)(uintptr_t)(*(feature_data + 1)) =
			(m->pclk / (m->linelength - 80)) * m->grabwindow_width;
		break;
	case SENSOR_FEATURE_GET_FRAME_CTRL_INFO_BY_SCENARIO:
		*(feature_data + 1) = 1;
		*(feature_data + 2) = imgsensor_info.margin;
		break;
	case SENSOR_FEATURE_GET_BINNING_TYPE:
		switch (*(feature_data + 1)) {
		case MSDK_SCENARIO_ID_CAMERA_CAPTURE_JPEG:
		case MSDK_SCENARIO_ID_CUSTOM3:
			*feature_return_para_32 = 1;
			break;
		default:
			*feature_return_para_32 = 2;
			break;
		}
		*feature_para_len = 4;
		break;
	default:
		break;
	}
	return ERROR_NONE;
}

static struct SENSOR_FUNCTION_STRUCT sensor_func = {
	open,
	get_info,
	get_resolution,
	feature_control,
	control,
	close
};

UINT32 HI1631Q_MIPI_RAW_SensorInit(struct SENSOR_FUNCTION_STRUCT **pfFunc)
{
	if (pfFunc != NULL)
		*pfFunc = &sensor_func;
	return ERROR_NONE;
}
