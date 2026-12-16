"""Stage 2, use the original panel in offscreen Qt and sample its displayed frames."""
from target_panel import Monitor, Panel, W, C, Thread, rclpy, time, np
import csv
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
log.writerow('wall sim phase live frame err_mm tx ty tz x y z angle_deg turn_deg tool_deg'.split())
start=time.monotonic()
base=None
previous=None
phase=None
def check():
    global base,previous,phase
    t=time.monotonic()
    if t-start>150:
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
    if not step:
        print('COMPLETE',w.error.text())
        app.quit()
        return
    if phase!=step:
        print(step,sim,w.speed.value())
        phase=step
        if phase == 'manual_z':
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
        log.writerow([t,sim,phase,int(t-n.seen<.4),int(new),metrics[0],*n.actual[1],tf.x,tf.y,tf.z,metrics[2],target,tool])
timer=C.QTimer()
timer.timeout.connect(check)
timer.start(8)
try:app.exec_()
finally:
    f.close()
    rclpy.try_shutdown()
    worker.join(timeout=3)
    n.destroy_node()
