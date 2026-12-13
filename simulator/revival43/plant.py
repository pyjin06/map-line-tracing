"""Speculative plant extensions; untouched conditions use the original dynamics."""

from collections import deque
import math

from vehicle import Vehicle


class RevivalVehicle(Vehicle):
    def __init__(self,cfg,start,extra):
        super().__init__(cfg,start)
        self.extra=extra
        self.delay=deque(maxlen=extra.ir_delay_ms+extra.ir_skew_ms+1)
        self.last_tick=-1
        self.extra_reverse_gain=-math.expm1(-self.dt*1000/extra.reverse_tau_ms) if extra.reverse_tau_ms else 0.

    def _wheel(self,speed,pwm,motor_gain):
        e=self.extra
        if e.pwm_exponent==1 and not e.reverse_tau_ms:
            return super()._wheel(speed,pwm,motor_gain)
        dead=self.cfg.pwm_deadband
        proportion=max(0.,(abs(pwm)-dead)/(399-dead))
        target=math.copysign(proportion**e.pwm_exponent*self.cfg.top_speed_m_s*motor_gain,pwm)
        if not target: gain=self.coast
        elif target<0 and e.reverse_tau_ms: gain=self.extra_reverse_gain
        elif target*speed>=0 and abs(target)>abs(speed): gain=self.rise
        else: gain=self.fall
        return speed+(target-speed)*gain

    def step(self,left_pwm,right_pwm):
        if not self.extra.longitudinal_turn_loss:
            return super().step(left_pwm,right_pwm)
        x,y=self.x,self.y
        super().step(left_pwm,right_pwm)
        # Wheel travel still drives counts. This term changes floor translation
        # alone so an encoder cannot directly observe this kind of slip.
        loss=self.extra.longitudinal_turn_loss*min(1.,abs(self.vl-self.vr)/max(.1,self.cfg.top_speed_m_s))
        self.x=x+(1-loss)*(self.x-x)
        self.y=y+(1-loss)*(self.y-y)

    def infrared(self,mask,tick):
        ir,p,probes=super().infrared(mask,tick)
        d=self.extra.ir_delay_ms
        k=self.extra.ir_skew_ms
        if not (d or k): return ir,p,probes
        if tick!=self.last_tick:
            self.delay.appendleft(ir)
            self.last_tick=tick
        latencies=(d+k,d,d+(k+1)//2,d+k//3)
        reported=sum((8>>i)&self.delay[min(len(self.delay)-1,delay)] for i,delay in enumerate(latencies))
        return reported,p,probes
