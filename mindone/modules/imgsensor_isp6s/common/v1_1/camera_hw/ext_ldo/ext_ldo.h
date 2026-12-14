/* SPDX-License-Identifier: GPL-2.0 */
/*
 * External 4-channel camera LDO driver (WL2864C / ET5904 / AW37004 at I2C 0x28)
 * for Infinix X676C (MT6789)
 */
#ifndef __IMGSENSOR_HW_EXT_LDO_H__
#define __IMGSENSOR_HW_EXT_LDO_H__

#include <linux/mutex.h>

extern struct mutex ext_ldo_mutex;

int ext_ldo_init(void);
void ext_ldo_exit(void);
int single_ldo_control(int pin, unsigned int voltage_uv);
int single_ldo_disable(int pin);

#endif /* __IMGSENSOR_HW_EXT_LDO_H__ */
