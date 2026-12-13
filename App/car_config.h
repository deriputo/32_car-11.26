#ifndef CAR_CONFIG_H
#define CAR_CONFIG_H

#include <stdbool.h>

/* 新赛题考核项 1～10。距离为车体中心行程，以下均为上车标定初值。 */
#define CENTER_WHITE_MAX_CM        30.0f
#define CENTER_WHITE_MAX_MS        1500U
#define CENTER_WHITE_PPS           35.0f   // 与外环巡航目标一致
#define LAUNCH_WHITE_PPS           25.0f
#define LAUNCH_PROBE_OUTER_PPS     28.0f
#define LAUNCH_PROBE_INNER_PPS     16.0f
#define LAUNCH_STRAIGHT_CM          2.0f
#define LAUNCH_SWEEP_R_CM           3.0f
#define LAUNCH_SWEEP_L_CM           6.0f
#define START_WHITE_MAX_CM         18.0f
#define START_ENTRY_END_CM         70.0f
#define START_ENTRY_DIFF_CM         5.0f
#define START_ENTRY_PULL_MS       180U
#define TASK_APPROACH_MIN_CM       35.0f
#define TASK_APPROACH_MAX_CM       60.0f
#define LAUNCH_WHITE_MAX_CM        15.0f
#define LAUNCH_WHITE_MAX_MS        1500U
#define START_DASH_CRUISE_PPS       25.0f
#define START_DASH_PULL_MIN_CM      55.0f
#define START_DASH_PULL_INNER_PPS   25.0f
#define START_DASH_PULL_OUTER_PPS   35.0f
#define START_TO_S_CURVE_CM       115.0f   // 跨过底边虚线后，见黑切段
#define S_CURVE_MIN_CM            160.0f
#define TASK_CLEAR_WHITE_CM         4.5f   // 从次列下降沿首拍起算
#define TASK_CODE_WINDOW_CM        15.0f   // 两列确认上升沿之间的最大距离
#define TASK_SEARCH_MAX_CM        180.0f   // 首列搜索超距时按默认码进入大弯
#define TASK_FALLBACK_MIN_CM        20.0f
#define TASK_GAP_CENTER_TICKS        5U
#define TASK_GAP_FAST_PPS          35.0f
#define TASK_GAP_STRAIGHT_CM       20.0f
#define TASK_GAP_LEFT_CM            5.0f
#define TASK_GAP_RIGHT_CM          10.0f
#define TASK_GAP_MAX_CM            38.0f
#define TASK_GAP_MAX_MS          2000U
#define TASK_WHITE_PROBE_CM         19.0f
#define TASK_GAP_FALLBACK_MIN_CM   100.0f
#define TASK_GAP_FALLBACK_CM         5.0f
#define TASK_FALLBACK_CODE           1U
#define TASK_CODE_MARGIN_CM        10.0f   // 窗口结束时仍压线，允许走出的额外距离
#define TASK_STRIPE_TICKS           2U     // 横带进入和离开均需连续确认
#define TASK_CRUISE_PPS            25.0f
#define TASK_STRIPE_PPS            25.0f

#define TASK_TO_CURVE_CM            5.0f   // 离开任务码后，到允许第一个圆弧缺口的距离
#define CURVE_DASH_TURN_RIGHT     false   // 附图从底边向东进入，逆时针左转
#define CURVE_DASH_RADIUS_CM       34.0f   // 车体中心的圆弧半径
#define CURVE_DASH_GAP_MAX_DEG     16.0f   // 标准半径圆弧的转角上限
#define CURVE_DASH_RECOVER_RADIUS_CM  20.0f   // 偏出圆外侧时的紧半径内切弧
#define CURVE_DASH_RECOVER_MAX_DEG    90.0f   // 紧半径内切弧的最大搜线转角
// 偏内时先向外修正，再沿较大的半径捕线。距离和时间均从进入跨缺口阶段起算。
#define CURVE_TRACK_PPS             30.0f
// 轮速对按相对圆心的内、外轮顺序排列
#define CURVE_CENTER_PAIR          {28, CURVE_TRACK_PPS}
#define CURVE_OUTER_EDGE_PAIR      {12, 34}
#define CURVE_OUTER_CENTER_PAIR    {19, 32}
#define CURVE_INNER_CENTER_PAIR    {CURVE_TRACK_PPS, 24}
#define CURVE_INNER_EDGE_PAIR      {36, 16}
#define CURVE_OPEN_CM                5.0f
#define CURVE_OPEN_PPS              24.0f
#define CURVE_OPEN_TRIM_PPS          4.0f
#define CURVE_BIAS_MS              220U   // 偏内从末次见线起算，紧弧内切从进入恢复起算
#define CURVE_WIDE_RADIUS_CM        52.0f
#define CURVE_WIDE_MAX_DEG          16.0f
#define CURVE_INNER_SEARCH_MS     1200U
#define CURVE_INNER_SEARCH_CM       22.0f
// 转角来自轮差，当前码盘每个差分脉冲约 4.24°。出口须同时有行程和偏内探头证据。
#define CURVE_EXIT_MIN_CM          165.0f
#define CURVE_EXIT_EDGE_DEG        170.0f
#define CURVE_EXIT_CENTER_DEG      180.0f
#define CURVE_EXIT_TARGET_DEG      162.0f
#define CURVE_EXIT_MAX_TRIM_DEG     25.0f
#define CURVE_EXIT_TAPER_DEG        20.0f   // 约五个轮差脉冲，给电机余转留量
#define CURVE_EXIT_TRIM_MS         700U   // 只在出圆初期允许用旧探头信号主动回正
#define CURVE_EXIT_MAX_MS         2000U
#define CURVE_EXIT_MAX_CM           40.0f
#define CURVE_EXIT_ALIGN_CM          3.0f
#define CURVE_EXIT_ALIGN_PPS        21.0f
#define CURVE_EXIT_DAMP_TICKS        8U
#define CURVE_DASH_BLIND_DEG        0.0f
#define CURVE_SPEED_SCALE           0.93f
#define CURVE_EXIT_SCALE            0.85f
#define CURVE_EXIT_PPS             (CURVE_TRACK_PPS * CURVE_EXIT_SCALE)
#define DASH_COAST_CM               2.0f
#define DASH_COAST_PPS             30.0f
#define DASH_GENTLE_INNER_PPS      20.0f
#define DASH_GENTLE_OUTER_PPS      26.0f
#define DASH_PROBE_CM               6.0f
#define DASH_SWEEP_CM               5.0f
#define CURVE_DASH_OUTER_PPS       (CURVE_TRACK_PPS * CURVE_SPEED_SCALE)
#define CURVE_SIGN_ARM_DEG        140.0f
#define CURVE_ARC_STOP_DEG        205.0f
#define CURVE_DASH_MIN_TOTAL_CM   100.0f   // 计入跨弧形缺口的有效行程
#define CURVE_DASH_EXIT_SOLID_CM   10.0f   // 必须长于赛道上单段弧形虚线

#define LINE_LOST_TICKS             4U
#define CURVE_GAP_WHITE_TICKS       2U
#define RIGHT_OUTER_TICKS           3U
#define RIGHT_DEPART_PPS           25.0f
#define RIGHT_SYNC_TRIM_PPS         4.0f
#define RIGHT_CENTER_TRIM_PPS       2.0f
#define RIGHT_OUTER_INNER_PPS      20.0f
#define RIGHT_OUTER_FAST_PPS       28.0f
#define RIGHT_CENTER_TICKS          3U
#define RIGHT_SYNC_CM               4.0f
#define RIGHT_FALLBACK_CM          19.0f
#define RIGHT_LATE_CM              25.0f
#define DASH_CENTER_CLEAR_TICKS     3U
#define CORNER_LOST_WHITE_TICKS     6U
#define SINGLE_CENTER_WHITE_TICKS  4U
#define CURVE_INSIDE_GAP_TICKS     4U
#define SINGLE_SOLID_RECOVER_TICKS 10U
#define UNEXPECTED_WHITE_TICKS      8U
#define CORNER_MAX_DEG            180.0f
#define CORNER_MIN_BLIND_DEG        0.0f

/* 三处转向标志与之后的实际直角。距离从本段捕线或灯灭起步处起算。 */
#define SETTLE_MS                   200U
#define SETTLE_TIMEOUT_MS          3000U
#define TURN_SIGN_TICKS               2U
#define SIGN_CLEAR_CM              10.0f
#define SIGN_CRUISE_PPS            30.0f
#define SIGN_CLEAR_PPS             28.0f
#define RIGHT_SIGN_AFTER_CURVE_CM   5.0f
#define LEFT1_SIGN_AFTER_TURN_CM    5.0f
#define LEFT2_SIGN_AFTER_TURN_CM    5.0f

#define RIGHT_90_MASK_WIDE          0x0EU
#define RIGHT_90_MASK_NARROW        0x0CU
#define LEFT_90_MASK_WIDE           0x07U
#define LEFT_90_MASK_NARROW         0x03U
#define CORNER_90_TICKS               2U
#define CORNER_90_ADVANCE_CM        2.0f
#define CORNER_90_ADVANCE_PPS      28.0f
#define CORNER_90_PIVOT_PPS        38.0f
#define LEFT2_CORNER_PIVOT_PPS     28.0f
#define PIVOT_BRAKE_DEG            40.0f
#define PIVOT_MID_DEG              55.0f
#define PIVOT_FINAL_DEG            70.0f
// 依次为制动、中段、末段及外探头压线时的目标轮速
#define PIVOT_STANDARD_PPS         {32, 26, 22, 20}
#define PIVOT_LEFT2_PPS            {LEFT2_CORNER_PIVOT_PPS, 25, 20, 18}
#define PIVOT_SETTLE_TICKS          4U
#define PIVOT_SETTLE_MS           180U
#define PIVOT_SETTLE_PPS           24.0f
#define CORNER_90_MAX_DEG         145.0f
#define CORNER_90_MIN_BLIND_DEG    65.0f

/* 双横线、无迹环岛和斑马线。距离均从本路段入口起算。 */
#define ISLAND1_MIN_CM             0.0f
// V2.6A：从第一环岛出口起算的有效里程，避开弯道和双横线。
#define LINK_FIRST_BEGIN_CM    55.0f
#define LINK_FIRST_END_CM      95.0f
#define LINK_SECOND_BEGIN_CM  135.0f
#define LINK_SECOND_END_CM    170.0f
#define LINK_STABLE_TICKS       4U
#define LINK_BOOST_PPS          5.0f
#define FINISH_BOOST_PPS        3.0f
#define TASK_BOOST_BEGIN_CM     6.0f
#define TASK_BOOST_END_CM      29.0f
#define TASK_REAR_MIN_CM       44.5f
#define LINK_TAPER_CM           4.0f

#define ISLAND2_MIN_CM           185.0f
#define DOUBLE_BAR_BRIDGE_CM        6.0f
#define DOUBLE_BAR_BRIDGE_MS      240U
#define DOUBLE_LINE_TICKS            2U
#define DOUBLE_LINE_MIN_GAP_CM     1.5f
#define DOUBLE_LINE_MAX_GAP_CM    15.0f
#define DOUBLE_LINE_PPS           36.0f
#define ISLAND_ENTRY_CM            2.0f
#define ISLAND_LEFT_RADIUS_CM     10.0f
#define ISLAND_RIGHT_RADIUS_CM    10.0f
#define ISLAND_RING_BLIND_DEG    318.0f
#define ISLAND_RING_CAPTURE_TICKS   3U
#define ISLAND_RING_MAX_DEG      375.0f
#define ISLAND_RING_OUTER_PPS     58.0f
// 四个环岛动作共享捕线阈值。慢速出口配置只用于第二环岛第一圈。
#define RING_BRAKE_DEG             300.0f
#define RING_FINAL_DEG             350.0f
#define RING_SWEEP_DEG             345.0f
#define RING_FAST_CENTER_DEG       360.0f
#define RING_EXIT_PPS               48.0f
#define RING_FINAL_PPS              42.0f
#define RING_CANDIDATE_MS          120U
#define RING_BAR_GUARD_TICKS         4U
#define RING_EDGE_TICKS              7U
#define RING_SEARCH_MS             400U
#define RING_SEARCH_CM               6.0f
#define RING_SEARCH_INNER_PPS       10.0f
#define RING_SEARCH_OUTER_PPS       22.0f
#define RING_SEARCH_CENTER_PPS      16.0f
#define ISLAND_MID_ALIGN_CM        0.0f
#define ISLAND_EXIT_CALM_CM       10.0f
// 换圈。DIFF_CM 表示两轮行程之差，其他 CM 表示车体中心行程。
#define ISLAND_ALIGN_SHORT_CM      3.0f    // 单中灯捕线后的快速回正窗口
#define ISLAND_ALIGN_PROBE_CM      6.0f    // 斜压线时沿用较长的跟线窗口
#define ISLAND_ALIGN_RECENTER_CM   2.0f
#define ISLAND_ALIGN_PULL_MS        240U   // 从最后一次外侧见黑算起
#define ISLAND_ALIGN_PULL_DIFF_CM   3.0f   // 抵消出环余转后，结束强纠偏
#define ISLAND_ALIGN_SWEEP_DIFF_CM  5.0f   // 首扫所需净轮差
#define ISLAND_ALIGN_FRESH_DIFF_CM  2.0f   // 本次搜线本身也必须确实转动
#define ISLAND_ALIGN_SWEEP_MAX_CM   7.0f
#define ISLAND_ALIGN_RETURN_DIFF_CM 7.0f   // 反扫从换向当拍重新计量
#define ISLAND_ALIGN_RETURN_MAX_CM 10.0f
#define ISLAND_ALIGN_OUTER_PPS     28.0f
#define ISLAND_ALIGN_INNER_PPS     12.0f
#define ISLAND_ALIGN_MAX_CM       28.0f
#define ISLAND_ALIGN_MAX_MS       2500U
#define FINISH_MIN_CM             95.0f  // reduce speed and bridge nuisance bars
#define FINISH_DETECT_CM         109.0f
#define TASK_EDGE_CONFIRM_CM       6.0f
#define TASK_EDGE_CONFIRM_MS     300U
#define TASK_NOMINAL_GAP_CM       17.0f
#define ZEBRA_ENTRY_TICKS            2U
#define FINISH_CROSS_CM           18.0f
#define FINISH_CROSS_PPS          36.0f

#endif
