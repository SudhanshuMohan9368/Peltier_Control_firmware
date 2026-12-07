#pragma once

// Serial command parser (115200 baud):
//   run <temp>  — cool to target
//   heat <temp> — heat to target
//   stop        — disable everything
//   temp <val>  — update target on the fly
//   fan_on / fan_off / fan_auto
//   status      — print state once
//   can_id <id> | invert_on | invert_off | save | config
void checkSerial();
