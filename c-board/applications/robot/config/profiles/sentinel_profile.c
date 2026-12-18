/**
 * @file sentinel_profile.c
 * @brief 哨兵机器人 profile 实现
 *
 * M1-M2：编译期常量校验。
 * M3：接入裁判战斗快照。
 * M4：接入投送控制许可。
 */

#include "sentinel_profile.h"

#include <stddef.h>

#include "sentinel_config.h"
#include "sentinel_referee.h"

/*============================================================================
 * 编译期校验
 *============================================================================*/
#if SENTINEL_AUTO_DELIVER_ENABLED != 0U
#error "SENTINEL_AUTO_DELIVER_ENABLED must be 0 before M4 real-board validation"
#endif

#if SENTINEL_AUTO_ALIGN_ENABLED != 1U
#error "SENTINEL_AUTO_ALIGN_ENABLED must be 1 for sentinel profile"
#endif

#if SENTINEL_REQUIRE_REFEREE
#if !REFEREE_ENABLE
#error "SENTINEL_REQUIRE_REFEREE=1 but REFEREE_ENABLE=0"
#endif
#endif

/*============================================================================
 * 对外接口
 *============================================================================*/

bool SentinelProfile_Init(void)
{
    return true;
}

void SentinelProfile_Update(const SentinelRuntimeInput *input,
                            SentinelRuntimeOutput *output)
{
    if (output == NULL) {
        return;
    }

    (void)input;

    output->auto_align_enabled  = (SENTINEL_AUTO_ALIGN_ENABLED != 0U);
    output->auto_deliver_allowed = (SENTINEL_AUTO_DELIVER_ENABLED != 0U);
    output->spin_enabled      = true;
    output->target_policy     = SENTINEL_TARGET_POLICY;
}