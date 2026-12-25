class PID:
    def __init__(s,kp,ki,kd,lo=-100,hi=100):
        s.kp,s.ki,s.kd,s.lo,s.hi=kp,ki,kd,lo,hi; s.i=0; s.prev=None
    def step(s,setpoint,meas,dt):
        e=setpoint-meas; s.i=max(-150,min(150,s.i+e*dt))
        d=0 if s.prev is None else (e-s.prev)/dt; s.prev=e
        return max(s.lo,min(s.hi,s.kp*e+s.ki*s.i+s.kd*d))
def simulate(kp,ki,kd,target=120.0,seconds=6.0,dt=0.02):
    pid=PID(kp,ki,kd); speed=0.0; peak=0; hist=[]
    for n in range(int(seconds/dt)):
        t=n*dt; load=18 if t>=3 else 0
        u=pid.step(target,speed,dt)
        speed+=dt*((u*2.0-load)-speed)/0.45; peak=max(peak,speed); hist.append((t,speed))
    settle=next((t for t,v in hist if all(abs(x-target)<2.4 for _,x in hist[int(t/dt):])),seconds)
    return peak,settle,hist[-1][1]
def main():
    for gains in [(1.2,0.4,0.02),(2.5,1.2,0.08),(4.0,2.0,0.15)]:
        peak,settle,final=simulate(*gains)
        print(f"Kp={gains[0]} Ki={gains[1]} Kd={gains[2]} -> peak {peak:.1f} rpm, overshoot {max(0,peak-120)/1.2:.1f}%, settle {settle:.2f}s, final {final:.1f} rpm")
if __name__=="__main__": main()
