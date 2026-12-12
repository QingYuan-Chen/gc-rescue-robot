#ifndef ROBOT_CAPTURE_P1_H
#define ROBOT_CAPTURE_P1_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    CAPTURE_P1_IDLE = 0U,
    CAPTURE_P1_OPEN_WAIT,        /* 等停稳 + 云台 P1 稳定 (400ms) + 张爪到位 (250ms) */
    CAPTURE_P1_PRE_SCAN,         /* P1 静止 3 帧中值锁点 + 蓝块/伴生预检 */
    CAPTURE_P1_ALIGN_TURN,       /* |y| > 40 mm 原地微调对正（最多 1 次） */
    CAPTURE_P1_FINAL_DRIVE,      /* 180 mm/s 短距定距进爪 + P1 实时蓝块哨兵 */
    CAPTURE_P1_WAIT_STOP,        /* 等 wheel_io_is_stopped() 确认进爪停稳 */
    CAPTURE_P1_CLOSING,          /* 闭爪 (2300us) 并等待 350 ms 到位 */
    CAPTURE_P1_POST_VERIFY,      /* P1 静止 3 帧环内复检裁决 */
    CAPTURE_P1_REJECT_OPEN,      /* 违规/混装/空抓松爪并等待 250 ms */
    CAPTURE_P1_REJECT_BACK,      /* 300 mm/s 锁航向倒车 180 mm 脱离 */
    CAPTURE_P1_WAIT_REJECT_STOP  /* 等倒车电制动停稳 */
} capture_p1_state_t;

typedef enum
{
    CAPTURE_P1_RES_NONE = 0U,
    CAPTURE_P1_RES_OK,
    CAPTURE_P1_RES_ABORTED,
    CAPTURE_P1_RES_EMPTY,
    CAPTURE_P1_RES_BLUE_HAZARD,        /* 预检或进爪途中发现蓝块拦截 */
    CAPTURE_P1_RES_BLUE_REJECTED,      /* 闭爪复检环内含蓝块，已松爪倒车脱离 */
    CAPTURE_P1_RES_FIRST_TRIP_INVALID, /* 首趟非单绿块，已松爪倒车脱离 */
    CAPTURE_P1_RES_MIXED_REJECTED,     /* 橙块混装他类或超载，已松爪倒车脱离 */
    CAPTURE_P1_RES_SCAN_TIMEOUT,
    CAPTURE_P1_RES_CHASSIS_ERR
} capture_p1_result_t;

typedef enum
{
    CAPTURE_LOAD_NONE = 0U,
    CAPTURE_LOAD_SUPPLY,   /* 1~2 个绿/黑块，送物资区（左半区） */
    CAPTURE_LOAD_CASUALTY  /* 1 个橙块，送伤员区（右半区） */
} capture_p1_load_type_t;

typedef struct
{
    capture_p1_load_type_t type;
    uint8_t green_count;
    uint8_t black_count;
    uint8_t orange_count;
    uint8_t blue_count;
} capture_p1_load_t;

typedef struct
{
    float ring_cx_mm; /* 椭圆环心 X（默认 119.0，安全范围 80..160） */
    float ring_cy_mm; /* 椭圆环心 Y（默认 0.0，安全范围 -30..30） */
    float ring_rx_mm; /* 普通物块 X 半轴（默认 35.0，安全范围 15..70） */
    float ring_ry_mm; /* 普通物块 Y 半轴（默认 53.0，安全范围 25..80） */
    float blue_rx_mm; /* 蓝块 X 半轴（默认 38.0，安全范围 15..70） */
    float blue_ry_mm; /* 蓝块 Y 半轴（默认 55.0，安全范围 25..80） */
} capture_p1_ring_config_t;

typedef struct
{
    bool valid;
    uint8_t member_count; /* 1=单块，2=天然双收 */
    uint8_t class_ids[2];
    float local_x_mm[2];
    float local_y_mm[2];
    float lock_range_mm; /* P0 终锁时的距离，用于线性插值椭圆门限 */
} capture_p1_target_hint_t;

typedef enum
{
    CAPTURE_P1_REJECT_NONE = 0U,
    CAPTURE_P1_REJECT_PRE_SCAN,
    CAPTURE_P1_REJECT_FINAL_DRIVE,
    CAPTURE_P1_REJECT_POST_VERIFY
} capture_p1_reject_stage_t;

/* P1 混抓/超载/伴生拒收时锁存的局域坐标证据（供上层写入冲突簇冷却表）。 */
typedef struct
{
    bool valid;
    bool from_ring_center;
    uint8_t class_mask;
    uint8_t member_count;
    float local_x_mm[2];
    float local_y_mm[2];
    float approach_yaw_rad;
    float car_x_mm;
    float car_y_mm;
} capture_p1_conflict_evidence_t;

typedef struct
{
    capture_p1_state_t state;
    capture_p1_result_t result;
    uint8_t class_mask;
    uint8_t locked_class_id;
    bool first_trip;
    uint8_t align_retries;
    uint8_t scan_samples;
    uint8_t verify_samples;
    float locked_x_mm;
    float locked_y_mm;
    float planned_drive_mm;
    float remaining_mm;
    capture_p1_load_t load;
    capture_p1_reject_stage_t reject_stage;
    bool reject_backed_out;
    capture_p1_conflict_evidence_t conflict_evidence;
    uint32_t state_enter_ms;
    uint32_t elapsed_ms;
} capture_p1_status_t;

void capture_p1_init(void);

/* 读写 P1 闭爪椭圆复检几何参数（线程安全，供串口 capture cfg/set 现场标定）。 */
void capture_p1_get_ring_config(capture_p1_ring_config_t *out);
bool capture_p1_set_ring_config(const capture_p1_ring_config_t *cfg);

/* 启动 P1 静止定距进爪与双检围拢：强制屏蔽蓝块；first_trip=true 时仅允许绿块掩码。 */
bool capture_p1_start(uint8_t class_mask, bool first_trip, uint32_t now_ms);

/* 携带 P0 静止终锁局域坐标提示启动解锁态 P1 抓取（hint==NULL 或无效时等价于无提示解锁态抓取）。 */
bool capture_p1_start_hint(uint8_t class_mask, const capture_p1_target_hint_t *hint,
                           uint32_t now_ms);

/* 立即中止夹取流程，运动中触发双高主动电制动急停。 */
void capture_p1_abort(void);

/* 在 100 Hz 控制主循环中调用，位于 approach_p0_step 之后、chassis_step 之前。 */
void capture_p1_step(uint32_t now_ms);

bool capture_p1_is_active(void);
void capture_p1_get_status(capture_p1_status_t *out);

const char *capture_p1_state_name(capture_p1_state_t state);
const char *capture_p1_result_name(capture_p1_result_t result);
const char *capture_p1_load_name(capture_p1_load_type_t type);

#endif
