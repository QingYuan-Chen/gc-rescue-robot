#include "debug/chassis_commands.h"
#include "debug/cli_guard.h"
#include "runtime/chassis.h"
#include "runtime/heading.h"
#include "runtime/wheel_io.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t tick;
static unsigned critical;
static bool claimed;
static heading_status_t heading;
static wheel_io_status_t wheel;

void test_enter(void) { critical++; }
void test_exit(void) { assert(critical != 0U); critical--; }
uint32_t osKernelGetTickCount(void) { return tick; }
bool wheel_io_chassis_set(float left, float right)
{
    (void)left;
    (void)right;
    claimed = true;
    return true;
}
bool wheel_io_chassis_claimed(void) { return claimed; }
void wheel_io_stop(void) { claimed = false; }
void wheel_io_brake_stop(void) { claimed = false; }
void wheel_io_get_status(wheel_io_status_t *status) { *status = wheel; }
void heading_get_status(heading_status_t *status) { *status = heading; }

static void command(char *line, const char *expected)
{
    char response[1024];
    assert(chassis_commands_execute(line, response, sizeof(response)));
    assert(strstr(response, expected) != NULL);
}

int main(void)
{
    chassis_init();
    heading = (heading_status_t){.valid = true, .fresh = true};
    tick = 0U;
    char vw[] = "chassis vw 100 0 100";
    command(vw, "OK chassis mode=1");
    char turn[] = "chassis turn 90";
    command(turn, "OK chassis mode=2");
    /* P1-8 回归：底盘运行中拒绝热改 turn/hold 参数，停稳至 IDLE 后才允许写入。 */
    {
        char turn_set_busy[] = "turn set kp 4";
        command(turn_set_busy, "ERR turn parameter or range");
        char hold_set_busy[] = "hold set kd 0.1";
        command(hold_set_busy, "ERR hold parameter or range");
    }
    char stop_for_cfg[] = "chassis stop";
    command(stop_for_cfg, "OK chassis stop");
    char turn_set[] = "turn set kp 4";
    command(turn_set, "OK turn set kp=4");
    char turn_slider[] = "turn set kd:0.2";
    command(turn_slider, "OK turn set kd=0.2");
    char hold_set[] = "hold set kd 0.1";
    command(hold_set, "OK hold set kd=0.1");
    char turn_brake_slider[] = "turn set brake:144";
    command(turn_brake_slider, "OK turn set brake=144");
    /* 制动减速度不能超过角加速度限制（默认 470°/s²）。 */
    {
        char turn_brake_big[] = "turn set brake 500";
        char response[1024];
        assert(chassis_commands_execute(turn_brake_big, response, sizeof(response)));
        assert(strstr(response, "ERR turn parameter or range") != NULL);
    }
    char turn_get[] = "turn get";
    command(turn_get, "OK turn kp_m=4000 kd_m=200");
    char hold_ki_slider[] = "hold set ki:0.1";
    command(hold_ki_slider, "OK hold set ki=0.1");
    char hold_izone[] = "hold set izone 5";
    command(hold_izone, "OK hold set izone=5");
    char hold_ilimit_slider[] = "hold set ilimit:5";
    command(hold_ilimit_slider, "OK hold set ilimit=5");
    char hold_get[] = "hold get";
    command(hold_get, "OK hold kp_m=2650 kd_m=100 ki_m=100");
    /* 转向环不开放积分参数。 */
    {
        char turn_ki[] = "turn set ki 0.1";
        char response[1024];
        assert(chassis_commands_execute(turn_ki, response, sizeof(response)));
        assert(strstr(response, "ERR turn parameter or range") != NULL);
    }
    char target_slider[] = "chassis turn:90";
    command(target_slider, "OK chassis mode=2");
    char straight[] = "chassis straight 100 200 500";
    command(straight, "OK chassis mode=3");
    char push[] = "chassis push 380 2000 350";
    command(push, "OK chassis mode=4");
    char push_get[] = "chassis push get";
    command(push_get, "OK push valid=1 trig=0 settled=0 v=380 target=350.0");
    char stop[] = "chassis stop";
    command(stop, "OK chassis stop");
    {
        char push_bad[] = "chassis push 380 2000 0";
        char response[1024];
        assert(chassis_commands_execute(push_bad, response, sizeof(response)));
        assert(strstr(response, "ERR chassis push") != NULL);
    }
    char bad[] = "chassis vw 900 0 100";
    char response[1024];
    assert(chassis_commands_execute(bad, response, sizeof(response)));
    assert(strstr(response, "ERR") != NULL);

    /* P1-8 回归：任务运行/武装态 CLI 严格白名单验证（放行查询/停机/遥测，拦截所有写参数与运动）。 */
    assert(cli_guard_allows_when_busy("help"));
    assert(cli_guard_allows_when_busy("ping"));
    assert(cli_guard_allows_when_busy("status"));
    assert(cli_guard_allows_when_busy("encoder"));
    assert(cli_guard_allows_when_busy("get report_ms"));
    assert(cli_guard_allows_when_busy("set report_ms 500"));
    assert(cli_guard_allows_when_busy("vofa off"));
    assert(cli_guard_allows_when_busy("vofa on chassis"));
    assert(cli_guard_allows_when_busy("vofa period 50"));
    assert(cli_guard_allows_when_busy("motor status"));
    assert(cli_guard_allows_when_busy("motor stop"));
    assert(cli_guard_allows_when_busy("speed get"));
    assert(cli_guard_allows_when_busy("speed stop"));
    assert(cli_guard_allows_when_busy("chassis get"));
    assert(cli_guard_allows_when_busy("chassis stop"));
    assert(cli_guard_allows_when_busy("chassis push get"));
    assert(cli_guard_allows_when_busy("chassis turn get"));
    assert(cli_guard_allows_when_busy("chassis hold get"));
    assert(cli_guard_allows_when_busy("turn get"));
    assert(cli_guard_allows_when_busy("hold get"));
    assert(cli_guard_allows_when_busy("imu get"));
    assert(cli_guard_allows_when_busy("mode get"));
    assert(cli_guard_allows_when_busy("servo get"));
    assert(cli_guard_allows_when_busy("qspi get"));
    assert(cli_guard_allows_when_busy("motion get"));
    assert(cli_guard_allows_when_busy("vision get"));
    assert(cli_guard_allows_when_busy("vision stat"));
    assert(cli_guard_allows_when_busy("vision base"));
    assert(cli_guard_allows_when_busy("vision base red"));
    assert(cli_guard_allows_when_busy("vision base blue"));
    assert(cli_guard_allows_when_busy("vision stream"));
    assert(cli_guard_allows_when_busy("vision stream off"));
    assert(cli_guard_allows_when_busy("vision stream on"));
    assert(cli_guard_allows_when_busy("vision stream on 100"));
    assert(cli_guard_allows_when_busy("approach get"));
    assert(cli_guard_allows_when_busy("approach stop"));
    assert(cli_guard_allows_when_busy("capture get"));
    assert(cli_guard_allows_when_busy("capture stop"));
    assert(cli_guard_allows_when_busy("deliver get"));
    assert(cli_guard_allows_when_busy("deliver cfg"));
    assert(cli_guard_allows_when_busy("deliver stop"));
    assert(cli_guard_allows_when_busy("mission get"));
    assert(cli_guard_allows_when_busy("mission cfg"));
    assert(cli_guard_allows_when_busy("mission stop"));
    assert(cli_guard_allows_when_busy("log get"));
    assert(cli_guard_allows_when_busy("log stat"));
    assert(cli_guard_allows_when_busy("log dump"));
    assert(cli_guard_allows_when_busy("log dump 30"));
    assert(cli_guard_allows_when_busy("log dump 30 del"));
    assert(cli_guard_allows_when_busy("log stream"));
    assert(cli_guard_allows_when_busy("log stream on"));
    assert(cli_guard_allows_when_busy("log stream off"));

    assert(!cli_guard_allows_when_busy("vision cfg 1 0x01 350"));
    assert(!cli_guard_allows_when_busy("vision cfg 0 0x7F 350 0"));
    assert(!cli_guard_allows_when_busy("turn set kp 4"));
    assert(!cli_guard_allows_when_busy("turn set kp:4"));
    assert(!cli_guard_allows_when_busy("hold set ki 0.2"));
    assert(!cli_guard_allows_when_busy("hold set ki:0.2"));
    assert(!cli_guard_allows_when_busy("chassis turn set kp 4"));
    assert(!cli_guard_allows_when_busy("chassis hold set kd 0.1"));
    assert(!cli_guard_allows_when_busy("chassis turn 90"));
    assert(!cli_guard_allows_when_busy("chassis turn:90"));
    assert(!cli_guard_allows_when_busy("chassis vw 100 0 100"));
    assert(!cli_guard_allows_when_busy("chassis straight 200 1000 500"));
    assert(!cli_guard_allows_when_busy("chassis push 380 2000 350"));
    assert(!cli_guard_allows_when_busy("straight 200 1000"));
    assert(!cli_guard_allows_when_busy("turn 90"));
    assert(!cli_guard_allows_when_busy("motor left 20 100"));
    assert(!cli_guard_allows_when_busy("speed target 50 50"));
    assert(!cli_guard_allows_when_busy("speed target left:50"));
    assert(!cli_guard_allows_when_busy("servo gimbal p1"));
    assert(!cli_guard_allows_when_busy("servo gripper open"));
    assert(!cli_guard_allows_when_busy("imu rate 0"));
    assert(!cli_guard_allows_when_busy("deliver set v_sup 300"));
    assert(!cli_guard_allows_when_busy("deliver anchor 0"));
    assert(!cli_guard_allows_when_busy("deliver start supply"));
    assert(!cli_guard_allows_when_busy("mission set v_bump 500"));
    assert(!cli_guard_allows_when_busy("mission corner s2"));
    assert(!cli_guard_allows_when_busy("mission first s1"));
    assert(!cli_guard_allows_when_busy("approach start green"));
    assert(!cli_guard_allows_when_busy("capture start green"));
    assert(!cli_guard_allows_when_busy("log clear"));
    assert(!cli_guard_allows_when_busy("log mask 0x01"));
    assert(!cli_guard_allows_when_busy("log mask all"));
    assert(!cli_guard_allows_when_busy("unknown cmd"));

    assert(critical == 0U);
    puts("PASS: chassis command parsing, turn/straight, parameter set and CLI guard");
    return 0;
}
