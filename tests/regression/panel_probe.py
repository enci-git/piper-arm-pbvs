"""Stage 2, use the original panel in offscreen Qt and sample its displayed frames."""
from target_panel import EXCURSIONS, Monitor, Panel, W, C, Thread, rclpy, time, np
import csv
import sys
from scipy.spatial.transform import Rotation
app=W.QApplication([])
rclpy.init(args=['--ros-args','-p','use_sim_time:=true'])
n=Monitor()
worker=Thread(target=rclpy.spin,args=(n,),daemon=True)
worker.start()
w=Panel(n)
w.show()
f=open('results/qt.csv','x')
log=csv.writer(f)
log.writerow('wall sim phase live frame err_mm tx ty tz x y z angle_deg turn_deg tool_deg horizontal vertical depth roll pitch yaw edge bx by bz bw'.split())
start=time.monotonic()
base=None
previous=None
phase=None
wide = sys.argv[1:] == ['range']
if wide:
    w.speed.setValue(80)
    w.angular.setValue(18)
    schedule = []
    end = 2.
    schedule.append((end, 'stop'))
    for axis, values in enumerate(EXCURSIONS):
        for value in values:
            rate = 80 if axis < 3 else 10 if axis < 5 else 18
            duration = abs(value)/rate + (3 if axis in (3, 4) else 1.25)
            end += duration
            schedule.append((end, f'axis{axis}_{value}'))
            end += duration
            schedule.append((end, f'home{axis}_{value}'))
    for mode in ('eight', 'helix', 'random', 'circle', 'sweep', 'mixed'):
        end += dict(eight=22, helix=26, random=10, circle=11, sweep=13, mixed=10)[mode]
        schedule.append((end, mode))
        end += 5
        schedule.append((end, 'home_' + mode))

def check():
    global base,previous,phase
    t=time.monotonic()
    if t-start > (420 if wide else 180):
        print('TIMEOUT')
        app.quit()
        return
    metrics=n.metrics()
    sim=n.get_clock().now().nanoseconds/1e9
    if base is None:
        if not metrics or t-n.seen>.4 or w.last_frame is None:return
        base=sim
    elapsed=sim-base
    step=next((p for end,p in [(4,'stop'),(20,'sweep'),(27,'home'),(36,'circle'),(40,'home2'),
                                        (52,'rotate'),(60,'home3'),(76,'mixed'),(82,'home4'),(92,'manual_z'),(103,'home5'),(108,'stop2')] if elapsed<end),None)
    if wide:
        step = next((name for until, name in schedule if elapsed < until), None)
    if not step:
        print('COMPLETE',w.error.text())
        app.quit()
        return
    if phase!=step:
        print(step,sim,w.speed.value())
        phase=step
        if phase.startswith('axis'):
            axis, value = phase[4:].split('_')
            w.angular.setValue(10 if int(axis) in (3, 4) else 18)
            w.axes[int(axis)].setValue(int(value))
        elif phase == 'manual_z':
            w.press(C.Qt.Key_Z)
        else:
            w.select('stop' if phase=='stop2' else 'home' if phase.startswith('home') else phase)
    new=w.last_frame is not previous
    previous=w.last_frame
    if metrics:
        transform=n.buffer.lookup_transform('base_link','piper_tcp',rclpy.time.Time()).transform
        tf=transform.translation
        q=transform.rotation
        tcp=Rotation.from_quat([q.x,q.y,q.z,q.w])
        target=np.degrees((n.rot.inv()*n.actual[2]).magnitude())
        tool=np.degrees(((n.rot*n.workspace.tool).inv()*tcp).magnitude())
        log.writerow([t,sim,phase,int(t-n.seen<.4),int(new),metrics[0],*n.actual[1],tf.x,tf.y,tf.z,metrics[2],target,tool,
                      *w.motion.pos,*w.motion.angles,int(w.motion.mode=='edge'),*n.actual[2].as_quat()])
timer=C.QTimer()
timer.timeout.connect(check)
timer.start(8)
try:app.exec_()
finally:
    f.close()
    rclpy.try_shutdown()
    worker.join(timeout=3)
    n.destroy_node()
