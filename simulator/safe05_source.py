"""Reproduce the 32 SAFE05 tuning over the pinned original 05 main.c."""

import re

from controller import COMMITS
from run import source

SAFE05_MAIN = "variants/safe05/main.c"


def once(code, old, replacement):
    if code.count(old) != 1:
        raise ValueError(f"05 source no longer has one {old!r}")
    return code.replace(old, replacement, 1)


def generate_safe05(guard_body):
    """Same complete source for the PC mock and ARM build. No HAL simulation edits."""
    code = source(COMMITS["05"], "Src/main.c")
    code = once(code, '/* USER CODE END Includes */',
                '#include "safe05_33.h"\n/* USER CODE END Includes */')
    for k, old, new in (("MAIN_STRAIGHT_PWM",355,325),("RIGHT_STRAIGHT_PWM",340,310),
                        ("FAST_PWM",325,295),("CURVE_PWM",330,300)):
        code=once(code,f"#define {k} {old}",f"#define {k} {new}")
    code, n = re.subn(r"^static int safe_side\([^\n]*\) \{.*?^\}",
                      lambda _: guard_body, code, flags=re.M | re.S)
    if n != 1:
        raise ValueError("SAFE05 protection function not found")
    code=once(code, "right=safe_side(right,&applied_right,&right_ready);",
              "right=safe_side(right,&applied_right,&right_ready);\n"
              "    if (timer_was_running) diag_pwm33(&diag33,HAL_GetTick(),left,right,MAIN_STRAIGHT_PWM);")
    code,n=re.subn(r"^static void update_coordinate_input\(uint32_t now\) \{.*?^\}", """
static void update_safe_panel(uint32_t now) {
    unsigned keys=0;
    if (HAL_GPIO_ReadPin(GPIOG,GPIO_PIN_4)==GPIO_PIN_RESET) keys|=1;
    if (HAL_GPIO_ReadPin(GPIOG,GPIO_PIN_5)==GPIO_PIN_RESET) keys|=2;
    if (keys33(&safe_panel,keys,now)==D33_NEXT_FINISH) safe_selected_rule=(safe_selected_rule+1)%3U;
    turn_on_led(led33(&safe_panel,&diag33,now,D33_W,safe_selected_rule));
}""".lstrip(),code,flags=re.M|re.S)
    if n!=1: raise ValueError("SAFE05 panel function not found")
    for line in ("static uint8_t coordinate_keys_released = 1U;\n",
                 "static uint32_t coordinate_key_since = 0U;\n"):
        code=once(code,line,"")
    code=once(code,"  last_control=HAL_GetTick();","  last_control=HAL_GetTick();\n  lock33(&safe_panel,last_control);")
    code=once(code,"timer_was_running=0U;",
              "if (timer_was_running) lock33(&safe_panel,now);\n        timer_was_running=0U;")
    code=once(code,"update_coordinate_input(now);","update_safe_panel(now);")
    code=once(code,"reset_tracking_for_start(now);", """reset_tracking_for_start(now);
          lock33(&safe_panel,now);
          diag_start33(&diag33,now);
          safe_stripe=(FinishApproach){0};
          safe_run_rule=safe_selected_rule;""".lstrip("\n"))
    code=once(code,"if (finish_armed && raw==0x0FU) {", """diag_sensor33(&diag33,now,raw,course_phase,0,0);
      bool at_stripe=safe_run_rule ? finish_approach(&safe_stripe,raw,now) : raw==15U;
      if (safe_run_rule==2U && course_phase!=HOME_STRAIGHT && course_phase!=SENSOR_ONLY) at_stripe=false;
      if (finish_armed && at_stripe) {
          diag33.finish_called=true;""".lstrip("\n"))
    code=once(code,"update_course(raw,mask,now);", """update_course(raw,mask,now);
      unsigned fault=course_phase==SENSOR_ONLY ? (now-last_line_at>=LOST_MAP_MS ? 2U : 3U) : 0U;
      if (fault && !diag33.fault) diag33.fault=(uint8_t)fault;""".lstrip("\n"))
    return code


if __name__ == "__main__":
    from controller import ROOT

    target = ROOT / SAFE05_MAIN
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(generate_safe05(source(None, "tests/experiments/safe_side.h")),
                      encoding="utf-8", newline="\n")
