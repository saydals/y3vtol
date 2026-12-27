/* SPDX-License-Identifier: GPL-3.0-or-later */

#include "platform.h"

#include "fc/rc_modes.h"
#include "flight/position_hold.h"

bool positionHoldIsRequested(void)
{
    return IS_RC_MODE_ACTIVE(BOXPOSHOLD);
}
