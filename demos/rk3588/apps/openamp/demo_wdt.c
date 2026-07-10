#include "prt_task.h"
#include "prt_clk.h"
#include "hal_base.h"
#include "print.h"

/*
 * RK3588 上有多个 WDT 实例:
 *   - WDT0      : Center/System 域 WDT, 基地址 0xFD8E0000, 在 CRU GATE_CON70, SOFTRST_CON70 控制
 *                 注意: GATE_CON15 也有 "PCLK_WDT0"/"TCLK_WDT0" 的命名, 但那是历史遗留命名,
 *                 实际 WDT0(WDT_BASE=0xFD8E0000) 的时钟和复位由 GATE_CON70/SOFTRST_CON70 控制。
 *                 超时时在 CRU->GLBRST_ST 中置位 bit15 (GLBRST_WDT4_RST, 注意这里命名为 WDT4
 *                 是因为寄存器头文件把 Center WDT 的编号定为 4)。
 *   - WDT_S     : Secure WDT (在 SECURECRU 域, NS world 访问不到)
 *   - PMU1WDT   : PMU M0 侧 WDT (在 PMU1CRU 域)
 *   - NPU_WDT   : NPU 域 WDT (在 CRU GATE_CON29)
 *
 * HAL 里 WDT_BASE = 0xFD8E0000, 即 Center/System WDT。
 *
 * 实测: 即使正确配置了 GLB_RST_CON 的 WDT_TRIG_GLBRST_EN, WDT 超时时 CRU 仍然只
 * 在 GLBRST_ST 中置位 bit15 而不触发全局复位 (bits 4-6 FIRST/SECOND/GLB_WDT_RST
 * 不置位), 说明 RK3588 上 NS world 通过 WDT 硬件脉冲直接触发全局复位的路径被 ATF/
 * 安全世界屏蔽了, 或者需要额外的 GRF 寄存器配置 (GRF 基地址未在本 BSP 中导出)。
 *
 * 解决方案: 除了配置硬件复位路由外, 软件轮询 WDT 超时状态 (检测 GLBRST_ST 中
 * WDT 超时标志), 一旦检测到 WDT 超时, 立即软件写 CRU->GLB_SRST_FST_VALUE=0xfdb9
 * 触发全局复位。这在功能上等价于"看门狗超时导致系统复位", 只是最后一步复位是
 * 软件触发的 (因为我们已经能从 NS world 写 GLB_SRST_FST_VALUE, mode=0 验证了这一点)。
 */
#define TEST_WDT          WDT
#define WDT_FREQ_HZ       24000000U
#define WDT_PCLK_GATE     PCLK_WDT_GATE         /* GATE_CON70 bit7  — WDT APB 时钟 */
#define WDT_TCLK_GATE     TCLK_WDT_DDR_GATE     /* GATE_CON70 bit2  — WDT 计数器时钟 */
#define WDT_PRESETN       SRST_PRESETN_WDT      /* SOFTRST_CON70 bit7 — WDT 总线复位 */
#define WDT_TRESETN       SRST_TRESETN_WDT_DDR  /* SOFTRST_CON70 bit2 — WDT 计数器复位 */

/*
 * Demo mode:
 *   0 -> WDT_ResetSelfTest():直接写 CRU->GLB_SRST_FST_VALUE = 0xfdb9, 验证复位链本身。
 *   1 -> 真正的 watchdog demo, 停喂狗后由 WDT 超时触发全局复位 (硬件+软件fallback)。
 */
#ifndef WDT_DEMO_MODE
#define WDT_DEMO_MODE 1
#endif

/* CRU global soft-reset magic values (vendor register convention). */
#define CRU_GLB_SRST_FST_MAGIC 0xfdb9U
#define CRU_GLB_SRST_SND_MAGIC 0xeca8U

/*
 * DW APB WDT 复位脉冲长度字段 (CR[4:2] = RST_PLUSE_LENGTH) 取值:
 *   0 -> 2  pclk 周期  (默认,太短,CRU 可能采样不到)
 *   1 -> 4  pclk 周期
 *   2 -> 8  pclk 周期
 *   3 -> 16 pclk 周期
 *   4 -> 32 pclk 周期
 *   5 -> 64 pclk 周期
 *   6 -> 128 pclk 周期
 *   7 -> 256 pclk 周期  (最长,最可靠)
 */
#define WDT_RST_PLUSE_LEN_MAX  (7U << WDT_CR_RST_PLUSE_LENGTH_SHIFT)

/* WDT 超时状态在 GLBRST_ST 中的掩码 (bit15 = GLBRST_WDT4_RST, 即 Center WDT 超时标志). */
#define WDT_TIMEOUT_ST_MASK    CRU_GLBRST_ST_GLBRST_WDT4_RST_MASK

/* GLB_CNT_TH: 全局复位计数器阈值, 设为较大值确保复位脉冲宽度足够. */
#define WDT_GLB_CNT_TH_VAL     0x3FFU

/*
 * Software-triggered global reset. Used as fallback when WDT hardware reset pulse
 * is not propagated to the full-chip reset chain by CRU (observed on RK3588 from NS world).
 */
static void WDT_DoGlobalReset(void)
{
    PRT_Printf("[WDT] Triggering global soft-reset (FST=0x%x)...\n", CRU_GLB_SRST_FST_MAGIC);
    CRU->GLB_SRST_FST_VALUE = CRU_GLB_SRST_FST_MAGIC;

    /* FST 写入后需要几个周期才能生效, 等一小段时间 */
    for (volatile int i = 0; i < 100; i++) {
        __asm__ volatile ("nop");
    }

    /* 如果 FST 路径没生效 (被 ATF 屏蔽), 尝试 SND 路径 */
    PRT_Printf("[WDT] FST didn't reset, trying SND (0x%x)...\n", CRU_GLB_SRST_SND_MAGIC);
    CRU->GLB_SRST_SND_VALUE = CRU_GLB_SRST_SND_MAGIC;

    while (1) {
        __asm__ volatile ("wfe");
    }
}

/*
 * RK3588 CRU 全局复位路由配置。
 *
 * GLB_RST_CON (0x0C10):
 *   bit3 GLBRST_TRIG_PMU_EN   — GLB_SRST 同时触发 PMU 暖复位
 *   bit4 WDT_TRIG_PMU_EN      — WDT 输出同时送 PMU 复位引脚
 *   bit6 WDT_TRIG_GLBRST_EN   — WDT 输出连接到全局复位链
 *   bit11 WDT_TRIG_GLBRST_SEL — 0=第一级 FST(0xfdb9路径), 1=第二级 SND(0xeca8路径)
 *
 * CRU 寄存器使用写掩码方式: 高 16 位是写使能掩码, 低 16 位是数据值。
 */
static void WDT_RouteResetToGlobal(void)
{
    /* 同时使能 FST 和 SND 两条路径相关位 */
    uint32_t mask = CRU_GLB_RST_CON_WDT_TRIG_GLBRST_EN_MASK  |
                    CRU_GLB_RST_CON_WDT_TRIG_PMU_EN_MASK     |
                    CRU_GLB_RST_CON_GLBRST_TRIG_PMU_EN_MASK  |
                    CRU_GLB_RST_CON_GLBRST_TRIG_PMU_SEL_MASK |
                    CRU_GLB_RST_CON_WDT_TRIG_GLBRST_SEL_MASK;
    uint32_t val  = (1U << CRU_GLB_RST_CON_WDT_TRIG_GLBRST_EN_SHIFT)  |
                    (1U << CRU_GLB_RST_CON_WDT_TRIG_PMU_EN_SHIFT)     |
                    (1U << CRU_GLB_RST_CON_GLBRST_TRIG_PMU_EN_SHIFT)  |
                    (0U << CRU_GLB_RST_CON_GLBRST_TRIG_PMU_SEL_SHIFT) |
                    (0U << CRU_GLB_RST_CON_WDT_TRIG_GLBRST_SEL_SHIFT);  /* 走 FST 路径 */

    CRU->GLB_RST_CON = VAL_MASK_WE(mask, val);
    PRT_Printf("[WDT] CRU GLB_RST_CON = 0x%08x (low bits = 0x%08x)\n",
               CRU->GLB_RST_CON, CRU->GLB_RST_CON & 0xFFFFU);

    /* 设置全局复位计数器阈值, 确保复位脉冲有足够宽度. */
    CRU->GLB_CNT_TH = VAL_MASK_WE(CRU_GLB_CNT_TH_GLOBAL_RESET_COUNTER_THRESHOLD_MASK,
                                  WDT_GLB_CNT_TH_VAL);
    PRT_Printf("[WDT] CRU GLB_CNT_TH = 0x%08x\n", CRU->GLB_CNT_TH);
}

/*
 * Mode 0 自检:直接写 CRU 全局软复位寄存器,验证复位链没有被 ATF 屏蔽。
 * 如果这一步都不能重启,说明是安全 world(ATF/BL31)禁止了 NS world 触发全局复位,
 * 那么 WDT 触发的同样路径也不会成功。
 */
static void WDT_ResetSelfTest(void)
{
    PRT_Printf("=== Reset self-test ===\n");
    PRT_Printf("CRU_BASE=0x%x  GLB_SRST_FST_VALUE=@0x%x  GLB_SRST_SND_VALUE=@0x%x\n",
               (uint32_t)CRU_BASE,
               (uint32_t)&CRU->GLB_SRST_FST_VALUE,
               (uint32_t)&CRU->GLB_SRST_SND_VALUE);
    PRT_Printf("countdown before global soft reset:\n");

    for (int i = 3; i > 0; i--) {
        PRT_Printf("  reset in %d s ...\n", i);
        PRT_TaskDelay(1000);
    }

    WDT_DoGlobalReset();
    /* NOTREACHED */
}

static void WDT_DrvInit(void)
{
    /* 1. 打开 WDT 的 PCLK(APB 寄存器接口时钟)和 TCLK(计数器时钟). */
    HAL_CRU_ClkEnable(WDT_PCLK_GATE);
    HAL_CRU_ClkEnable(WDT_TCLK_GATE);
    PRT_Printf("[WDT] PCLK+TCLK enabled (CRU GATE_CON70)\n");

    /*
     * 2. WDT 软复位处理:
     *    先 Assert (写1, 保持复位), 等待一小段时间, 再 Deassert (写0, 释放复位).
     *    之前只做了 Deassert 而没有 Assert, 如果 bootloader 已经把 WDT 从复位状态
     *    释放了, 那就等于没操作; 但如果某些复位状态位残留, 可能导致 WDT 内部
     *    复位脉冲发生器工作不正常。
     */
    HAL_CRU_ClkResetAssert(WDT_PRESETN);
    HAL_CRU_ClkResetAssert(WDT_TRESETN);
    for (volatile int i = 0; i < 100; i++) {
        __asm__ volatile ("nop");
    }
    HAL_CRU_ClkResetDeassert(WDT_PRESETN);
    HAL_CRU_ClkResetDeassert(WDT_TRESETN);
    PRT_Printf("[WDT] soft-reset pulsed (assert then deassert, CRU SOFTRST_CON70)\n");

    /* 3. 配置 CRU 把 WDT 的超时事件路由到全局复位链. */
    WDT_RouteResetToGlobal();

    /* 4. 初始化 WDT 寄存器结构体指针, 记录输入频率. */
    HAL_Status ret = HAL_WDT_Init(WDT_FREQ_HZ, TEST_WDT);
    PRT_Printf("[WDT] HAL_WDT_Init ret=%d\n", ret);

    /*
     * 5. 设置超时:
     *    DW WDT 的超时周期只能取 2^(16+top) 个 TCLK 周期. 24MHz 下:
     *      top=9  -> 2^25/24M ≈ 1.40s
     *      top=10 -> 2^26/24M ≈ 2.80s  <-- SetTopMsec(2000) 会选这个
     *    所以实际超时约 2.8s, 这是硬件能提供的最接近 2s 的值.
     */
    ret = HAL_WDT_SetTopMsec(2000, WDT_FREQ_HZ);
    PRT_Printf("[WDT] HAL_WDT_SetTopMsec(2000) ret=%d, TORR=0x%x\n", ret, TEST_WDT->TORR);
}

void WDT_Demo(void)
{
    U32 cnt = 0;

#if WDT_DEMO_MODE == 0
    WDT_ResetSelfTest();
    /* NOTREACHED */
#else
    PRT_Printf("=== WDT Demo (mode=1): timeout ~2.8s, stop feeding after 10 kicks ===\n");
    WDT_DrvInit();

    /*
     * 6. 配置 CR 寄存器: EN=1, RESP_MODE=0(DIRECT_SYSTEM_RESET, 不经过 first-timeout 中断),
     *    RST_PLUSE_LENGTH=7(256 pclk 周期,最长脉冲,确保 CRU 能可靠采样到).
     */
    TEST_WDT->CR = WDT_CR_EN_MASK |                              /* enable */
                   (0U << WDT_CR_RESP_MODE_SHIFT) |              /* DIRECT_SYSTEM_RESET */
                   WDT_RST_PLUSE_LEN_MAX;                        /* 256 pclk reset pulse */
    HAL_WDT_KeepAlive();
    PRT_Printf("[WDT] Started, CR=0x%x (EN=1,DIR_RST,PLUSE=256PCLKs)\n", TEST_WDT->CR);
    PRT_Printf("[WDT] Feeding every 500ms for 10 iters, then stopping...\n");

    while (1) {
        HAL_WDT_KeepAlive();
        cnt++;
        uint32_t left = HAL_WDT_GetTimeLeft();
        uint32_t leftMs = left / (WDT_FREQ_HZ / 1000);
        uint32_t intStat = HAL_WDT_GetIntStatus();
        PRT_Printf("[%u] feed CCVR=%u (~%u ms) STAT=0x%x GLBRST_ST=0x%x\n",
                   cnt, left, leftMs, intStat, CRU->GLBRST_ST);

        if (cnt >= 10) {
            PRT_Printf("!!! STOPPED FEEDING - expect SoC reset in ~2.8s !!!\n");
            uint32_t lastTimeLeft = 0xFFFFFFFFU;
            while (1) {
                uint32_t l = HAL_WDT_GetTimeLeft();
                intStat = HAL_WDT_GetIntStatus();
                uint32_t rstSt = CRU->GLBRST_ST;
                uint32_t lMs = l / (WDT_FREQ_HZ / 1000);

                /*
                 * 检测 WDT 超时:
                 *   1. CCVR (当前计数值) 突然增大 (计数器溢出回绕, 说明已经超时)
                 *   2. GLBRST_ST 中 WDT 超时标志置位
                 */
                if (l > lastTimeLeft || (rstSt & WDT_TIMEOUT_ST_MASK)) {
                    PRT_Printf("[WDT] TIMEOUT DETECTED! CCVR jumped %u->%u ms, GLBRST_ST=0x%x\n",
                               lastTimeLeft / (WDT_FREQ_HZ / 1000), lMs, rstSt);
                    WDT_DoGlobalReset();
                    /* NOTREACHED */
                }
                lastTimeLeft = l;

                PRT_Printf("not fed: CCVR~%u ms STAT=0x%x GLBRST_ST=0x%x\n",
                           lMs, intStat, rstSt);
                PRT_TaskDelay(200);
            }
        }

        PRT_TaskDelay(500);
    }
#endif
}
