"""Native host C regression: one-cell count controller and independent safety cutoffs."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
CC = os.environ.get("CC", "gcc")
HARNESS = r'''
#include <assert.h>
#include <stdio.h>
#include "encoder_onebox_core.h"

static void CheckTargets(void) {
    OneBoxCore s;
    OneBoxOutput o;
    int i;
    OneBoxCore_Start(&s, 123, 456);
    assert(s.running && !s.ticks);
    for (i=0; i<100; ++i) {
        if (i%40==0) OneBoxCore_HostPing(&s);
        o=OneBoxCore_Step(&s,123 + i*4,456+i*4);
        assert(o.reason == ONEBOX_REASON_NONE);
        assert(o.pwm_l>=0 && o.pwm_l<=ONEBOX_MAX_PWM);
        assert(o.pwm_r>=0 && o.pwm_r<=ONEBOX_MAX_PWM);
    }
    o=OneBoxCore_Step(&s,123+ONEBOX_TARGET_L,
                       456+ONEBOX_TARGET_R);
    assert(o.reason==ONEBOX_REASON_DONE);
    assert(!s.running);
    assert(s.delta_l==ONEBOX_TARGET_L && s.delta_r==ONEBOX_TARGET_R);
    assert(o.pwm_l==0 && o.pwm_r==0);
}
static void CheckHostLoss(void) {
    OneBoxCore s; OneBoxOutput o={0,0,0}; uint32_t i;
    OneBoxCore_Start(&s,0,0);
    for (i=0;i<ONEBOX_LEASE_TICKS;i++) {
        o=OneBoxCore_Step(&s,i/4,i/4);
    }
    assert(o.reason==ONEBOX_REASON_HOST_LOST);
    assert(!s.running);
}
static void CheckReverse(void) {
    OneBoxCore s; OneBoxOutput o;
    OneBoxCore_Start(&s,200,300);
    OneBoxCore_HostPing(&s);
    o=OneBoxCore_Step(&s,150,301);
    assert(o.reason==ONEBOX_REASON_ENCODER);
}
static void CheckDivergence(void) {
    OneBoxCore s; OneBoxOutput o;
    OneBoxCore_Start(&s,0,0);
    o=OneBoxCore_Step(&s,800,400);
    assert(o.reason==ONEBOX_REASON_ENCODER);
}
static void CheckStall(void) {
    OneBoxCore s; OneBoxOutput o={0,0,0}; uint32_t i;
    OneBoxCore_Start(&s,0,0);
    for (i=0;i<ONEBOX_STALL_TICKS;i++) {
        if (i%80==0) OneBoxCore_HostPing(&s);
        o=OneBoxCore_Step(&s,0,0);
    }
    assert(o.reason==ONEBOX_REASON_STALL);
}
static void CheckTimeout(void) {
    OneBoxCore s; OneBoxOutput o={0,0,0}; uint32_t i;
    OneBoxCore_Start(&s,0,0);
    for (i=0;i<ONEBOX_MAX_TICKS;i++) {
        if (i%80U==0U) OneBoxCore_HostPing(&s);
        /* Move slowly enough to remain below 453 target, but no stall (<900 ticks). */
        o=OneBoxCore_Step(&s,(int32_t)(i/20U),(int32_t)(i/20U));
    }
    assert(o.reason==ONEBOX_REASON_TIMEOUT);
    assert(!s.running);
}
static void CheckExternalStop(void) {
    OneBoxCore s;
    OneBoxCore_Start(&s,0,0);
    OneBoxCore_Stop(&s,ONEBOX_REASON_USER_STOP);
    assert(!s.running && s.reason==ONEBOX_REASON_USER_STOP);
}
static void CheckSpeedPid(void) {
    OneBoxGains l={500,800,0},r={200,0,0},bad={10001,0,0};
    OneBoxSpeedPid a,b;
    OneBoxSpeedPid_Reset(&a);OneBoxSpeedPid_Reset(&b);
    assert(OneBoxGains_Valid(&l) && !OneBoxGains_Valid(&bad));
    assert(OneBoxSpeedPid_Step(&a,&l,1100,1000)>OneBoxSpeedPid_Step(&b,&r,1100,1000));
    assert(OneBoxSpeedPid_Step(&a,&l,5000,0)==ONEBOX_MAX_PWM);
    OneBoxSpeedPid_Reset(&a);
    assert(OneBoxSpeedPid_Step(&a,&l,1100,1100)==266);
    assert(ONEBOX_DEFAULT_P==4600U && ONEBOX_DEFAULT_I==35000U);
    assert(ONEBOX_PID_DT_S==0.001f);
    assert(OneBoxSpeedPid_Step(&a,&l,0,1000)==0 && !a.initialized);
}
static void CheckSharedArrival(void) {
    OneBoxCore s; OneBoxOutput o; float l,r;
    OneBoxCore_Start(&s,0,0);
    o=OneBoxCore_Step(&s,ONEBOX_TARGET_L,ONEBOX_TARGET_R-20);
    assert(o.reason==ONEBOX_REASON_NONE && o.pwm_l>0 && o.pwm_r>0);
    o=OneBoxCore_Step(&s,ONEBOX_TARGET_L+10,ONEBOX_TARGET_R-10);
    assert(o.reason==ONEBOX_REASON_DONE && o.pwm_l==0 && o.pwm_r==0);
    MotionConfig good={900,90,8000,130,800,180,1800,115};
    assert(MotionConfig_Valid(&good));
    good.cruise=6001; assert(!MotionConfig_Valid(&good));
    Motion_Sync(600,100,&l,&r); assert(l<r && r==600 && l>0);
    Motion_Sync(600,-100,&l,&r); assert(r<l && l==600 && r>0);
    Motion_SyncPD(600,0,100,0,&l,&r); assert(l<r && r==600);
    Motion_SyncPD(600,0,0,-100,&l,&r); assert(r<l && l==600);
    Motion_SyncSymmetric(600,900,20,0,&l,&r); assert(l<600 && r>600 && (int)(l+r+0.5f)==1200);
    Motion_SyncSymmetric(600,900,-20,0,&l,&r); assert(l>600 && r<600 && (int)(l+r+0.5f)==1200);
    OneBoxSpeedPid a,b; OneBoxGains g={0,0,0};
    OneBoxSpeedPid_Reset(&a); OneBoxSpeedPid_Reset(&b);
    assert(OneBoxSpeedPid_StepFF(&a,&g,&motion_ff_l,850,850)==
           OneBoxSpeedPid_StepFF(&b,&g,&motion_ff_r,850,850));
    assert(Motion_Base(0,850,850)>0 && Motion_Base(0,850,850)<=50);
    assert(Motion_DistanceDesired(10)<Motion_DistanceDesired(130));
    assert(Motion_AngleDesired(5,80)<Motion_AngleDesired(40,0));
}
static void CheckMulti(void) {
    OneBoxCore s; OneBoxOutput o;
    assert(!OneBoxCore_StartCells(&s,0,0,0,850));
    assert(!OneBoxCore_StartCells(&s,0,0,16,850));
    assert(OneBoxCore_StartCells(&s,0,0,5,850));
    assert(s.target_counts==5*ONEBOX_TARGET_L && s.timeout_ticks>6500);
    o=OneBoxCore_Step(&s,ONEBOX_TARGET_L,ONEBOX_TARGET_L);assert(!o.reason);
    o=OneBoxCore_Step(&s,5*ONEBOX_TARGET_L,5*ONEBOX_TARGET_L);assert(o.reason==ONEBOX_REASON_DONE);
    assert(OneBoxCore_StartCells(&s,0,0,15,350));
    assert(s.target_counts==15*ONEBOX_TARGET_L && s.timeout_ticks>20000);
}
int main(void) {
    CheckMulti();
    CheckSharedArrival();
    CheckSpeedPid();
    assert(ONEBOX_CELL_MM==180.0f && ONEBOX_TARGET_L==453L && ONEBOX_TARGET_R==453L);
    CheckTargets();CheckHostLoss();CheckReverse();
    CheckDivergence();CheckStall();CheckTimeout();CheckExternalStop();
    puts("encoder_onebox_native_test: PASS");
    return 0;
}
'''

def main():
    if not shutil.which(CC):
        raise SystemExit(f"No native C compiler: {CC}")
    with tempfile.TemporaryDirectory(prefix="onebox-core-") as d:
        src = Path(d) / "test.c"
        exe = Path(d) / ("test.exe" if os.name=="nt" else "test")
        src.write_text(HARNESS,encoding="utf-8")
        subprocess.run([CC, "-std=c99", "-Wall", "-Wextra", "-Werror",
                        "-I", str(ROOT / "include"),
                        str(ROOT / "src/encoder_onebox_core.c"),
                        str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)

if __name__ == "__main__":
    main()

# Motion errors stop a run but must not permanently disable explicit retry.
from pathlib import Path
root=Path(__file__).resolve().parents[2]
motion=(root/'src/encoder_onebox.c').read_text(encoding='utf-8')
assert 'fault_latched' not in motion
assert 'Motor_LockOutputs();' in motion and 'Motor_OneBoxUnlockOutputs()' in motion
assert 'command_timeout_latched' in (root/'src/motor.c').read_text(encoding='utf-8')

# Heading Hold uses angular progress, not a zero-count timer on each wheel.
header=(root/'include/encoder_onebox_core.h').read_text(encoding='utf-8')
assert '#define ONEBOX_LEASE_TICKS 1000U' in header
assert '#define ONEBOX_STALL_TICKS 900U' in header
hold=motion.split('void EncoderOneBox_ControlTick(void)',1)[1].split('    if (phase == 2U)',1)[0]
assert 'ONEBOX_REASON_STALL' not in hold
assert 'no_progress_ticks>=2500U' in hold and 'ONEBOX_LEASE_TICKS' in hold
assert 'stall_l>=ONEBOX_STALL_TICKS || stall_r>=ONEBOX_STALL_TICKS' in motion

# Heading Hold supports wrapped yaw; multi forward has a separate 180 deg guard.
assert 'AbsF(error)>180.0f' in hold
assert 'AbsF(error)>20.0f' not in hold
assert 'const float heading_limit=multi_cells?180.0f:20.0f;' in motion
assert 'AbsF(pivot_angle)>heading_limit' in motion
assert 'while (d > 180.0f) d -= 360.0f;' in motion
assert 'while (d < -180.0f) d += 360.0f;' in motion
