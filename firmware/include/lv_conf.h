/**
 * @file lv_conf.h
 * Configuration file for LVGL
 */

#ifndef LV_CONF_H
#define LV_CONF_H

#define LV_HOR_RES_MAX          480
#define LV_VER_RES_MAX          320

#define LV_COLOR_DEPTH          16

#define LV_MEM_CUSTOM           1
#define LV_MEM_CUSTOM_INCLUDE   <stdlib.h>
#define LV_MEM_CUSTOM_ALLOC     malloc
#define LV_MEM_CUSTOM_FREE      free

#define LV_USE_LOG              1
#define LV_LOG_LEVEL            LV_LOG_LEVEL_WARN

#define LV_USE_LABEL            1
#define LV_USE_BUTTON           1
#define LV_USE_CANVAS           0
#define LV_USE_OBJ              1
#define LV_USE_STYLE            1

#endif // LV_CONF_H
