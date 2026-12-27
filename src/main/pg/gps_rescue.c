/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <string.h>

#include "platform.h"

#ifdef USE_GPS_RESCUE

#include "config/config_reset.h"
#include "flight/gps_rescue.h"
#include "flight/vtol.h"

#include "pg/pg.h"
#include "pg/pg_ids.h"

#include "gps_rescue.h"

PG_REGISTER_ARRAY_WITH_RESET_FN(gpsRescueConfig_t, VTOL_PROFILE_COUNT, gpsRescueConfigs, PG_GPS_RESCUE, 6);

void pgResetFn_gpsRescueConfigs(gpsRescueConfig_t *instance)
{
    for (int i = 0; i < VTOL_PROFILE_COUNT; i++) {
        RESET_CONFIG(gpsRescueConfig_t, &instance[i],
            .minStartDistM = 15,
            .altitudeMode = GPS_RESCUE_ALT_MODE_MAX,
            .initialClimbM = 10,
            .ascendRate = 750,
            .returnAltitudeM = 30,
            .groundSpeedCmS = 750,
            .maxRescueAngle = 45,
            .rollMix = 150,
            .pitchCutoffHz = 75,
            .descentDistanceM = 20,
            .descendRate = 150,
            .targetLandingAltitudeM = 4,
            .disarmThreshold = 20,
            .throttleMin = 1100,
            .throttleMax = 1700,
            .throttleHover = 1275,
            .allowArmingWithoutFix = false,
            .sanityChecks = RESCUE_SANITY_FS_ONLY,
            .minSats = 8,
            .throttleP = 15,
            .throttleI = 15,
            .throttleD = 20,
            .velP = 8,
            .velI = 40,
            .velD = 12,
            .yawP = 20,
            .useMag = GPS_RESCUE_USE_MAG,
            .imuYawGain = 10,
            .descentBankLimit = 15,
            .bankLimit = 75
        );
        if (i == VTOL_PROFILE_AIRPLANE) {
            instance[i].returnAltitudeM = 50;
            instance[i].groundSpeedCmS = 1500;
            instance[i].descentDistanceM = 100;
            instance[i].throttleHover = 1350;
        }
    }
}

#endif // USE_GPS_RESCUE
