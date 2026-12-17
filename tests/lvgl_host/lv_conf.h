#ifndef LV_CONF_H
#define LV_CONF_H

#include <stdint.h>

#define LV_COLOR_DEPTH          1
#define LV_COLOR_16_SWAP        0

#define LV_MEM_CUSTOM           0
#define LV_MEM_SIZE             (32U * 1024U)
#define LV_MEM_ADR              0

#define LV_DISP_DEF_REFR_PERIOD 30
#define LV_INDEV_DEF_READ_PERIOD 30
#define LV_TICK_CUSTOM          0
#define LV_DPI_DEF              130

#define LV_DRAW_COMPLEX         1
#define LV_USE_LOG              0
#define LV_USE_ASSERT_NULL      1
#define LV_USE_ASSERT_MALLOC    1
#define LV_USE_ASSERT_STYLE     0
#define LV_USE_ASSERT_MEM_INTEGRITY 0
#define LV_USE_ASSERT_OBJ       0

#define LV_SPRINTF_CUSTOM       0
#define LV_USE_USER_DATA        1

/* Fonts matching remote_c3_proto/sdkconfig */
#define LV_FONT_MONTSERRAT_8    0
#define LV_FONT_MONTSERRAT_10   1
#define LV_FONT_MONTSERRAT_12   1
#define LV_FONT_MONTSERRAT_14   0
#define LV_FONT_MONTSERRAT_16   0
#define LV_FONT_DEFAULT         &lv_font_montserrat_12

/* Themes */
#define LV_USE_THEME_DEFAULT    0
#define LV_USE_THEME_BASIC      0
#define LV_USE_THEME_MONO       1

/* Disable demos/examples */
#define LV_USE_SNAPSHOT         0
#define LV_BUILD_EXAMPLES       0

#endif /* LV_CONF_H */
