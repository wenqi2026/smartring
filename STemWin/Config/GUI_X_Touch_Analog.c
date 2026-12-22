/**
 ******************************************************************************
 * @file    GUI_X_Touch_Analog.c
 * @brief   emWin analog touch layer. The four/ five hooks required by the
 *          emWin touch core are fed from the TSC2046/ADS7846 BSP (bsp_touch).
 ******************************************************************************
 */

#include "GUI.h"
#include "bsp_touch.h"

/*
 * emWin analog core call sequence per poll:
 *   GUI_TOUCH_X_ActivateX();  x = GUI_TOUCH_X_MeasureX();
 *   GUI_TOUCH_X_ActivateY();  y = GUI_TOUCH_X_MeasureY();
 * The channel selection is done inside TSC2046_ReadAdc(), so the Activate
 * hooks are left as no-ops.
 */

void GUI_TOUCH_X_ActivateX(void)
{
}

void GUI_TOUCH_X_ActivateY(void)
{
}

void GUI_TOUCH_X_Disable(void)
{
}

int GUI_TOUCH_X_MeasureX(void)
{
    return (int)TOUCH_ReadX();
}

int GUI_TOUCH_X_MeasureY(void)
{
    return (int)TOUCH_ReadY();
}
