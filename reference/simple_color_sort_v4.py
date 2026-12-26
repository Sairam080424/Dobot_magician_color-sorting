"""Fixed-station sorter. --start guides physical transfers, --auto uses saved trial, --resume checks HOME checkpoints. --test and --diagnose send no moves."""
import argparse, math, fcntl, subprocess, sys, select, itertools
from pathlib import Path
import cv2
import numpy as np
from datetime import datetime
import time, json
from collections import deque
from contextlib import contextmanager

import urllib.request as req
import urllib.error as errors
import http.client
from urllib.parse import urlsplit
import getpass

class MJPEG:
    def __init__(self, response):
        self.response=response
        self.buf=bytearray()

    def read(self):
        start=time.monotonic()
        while time.monotonic()-start<8:
            pos=self.buf.find(b'\xff\xd8')
            if pos>=0:
                del self.buf[:pos]
                end=self.buf.find(b'\xff\xd9',2)
                if end>=0:
                    data=bytes(self.buf[:end+2])
                    del self.buf[:end+2]
                    return data
            if len(self.buf)>12_000_000:
                raise RuntimeError('No valid MJPEG frame. Check /video and phone video settings.')
            chunk=self.response.read1(65536)
            if not chunk:
                raise RuntimeError('Phone closed the stream. Check IP Webcam is still running.')
            self.buf.extend(chunk)
        raise RuntimeError('No JPEG frame received in 8 seconds.')

import threading

class Latest:
    """Keep one compressed frame. Arrival time does not measure capture latency."""
    def __init__(self,source):
        self.source=source
        self.cv=threading.Condition()
        self.slot=None
        self.skipped=0
        self.error=None
        self.stop=threading.Event()
        self.worker=threading.Thread(target=self.pump,daemon=True)
        self.worker.start()

    def pump(self):
        try:
            while not self.stop.is_set():
                jpeg=self.source.read()
                with self.cv:
                    if self.slot is not None:
                        self.skipped+=1
                    self.slot=(jpeg,time.monotonic())
                    self.cv.notify()
        except Exception as exc:
            with self.cv:
                self.error=exc
                self.cv.notify()

    def read(self):
        with self.cv:
            if not self.cv.wait_for(lambda:self.slot is not None or self.error is not None,9):
                raise RuntimeError('No frames. Check the network and restart.')
            if self.error is not None:
                raise self.error
            (data,received),self.slot=self.slot,None
        img=cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_COLOR)
        if img is None:
            raise RuntimeError('Invalid JPEG. Restart the camera stream.')
        self.local_ms=(time.monotonic()-received)*1000
        return True,img

class NoRedirect(req.HTTPRedirectHandler):
    def redirect_request(self,*args):
        return None

@contextmanager
def stream(url):
    try:
        print('Connecting directly to phone...',flush=True)
        with opener.open(url,timeout=6) as response:
            kind=response.headers.get_content_type()
            print('HTTP',response.status,kind,flush=True)
            if kind in ('text/html','application/json','text/plain'):
                raise RuntimeError('Received a web page or message. Use the phone address ending in /video.')
            reader=Latest(MJPEG(response))
            try:
                yield reader
            finally:
                reader.stop.set()
                reader.worker.join(timeout=0.3)
    except errors.HTTPError as e:
        hint={401:'Login required or incorrect. Retry with --login.',403:'Access denied by server.',
              404:'Check the phone port and /video path.'}.get(e.code,'Check the IP Webcam address in Firefox.')
        raise RuntimeError(f'HTTP {e.code} {hint}') from None
    except (OSError,http.client.HTTPException) as e:
        raise RuntimeError(f'Connection error: {e}. Check current phone IP, port and shared network.') from None
    finally:
        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass

FILE=Path(__file__).resolve().with_name('simple_stations.json')
STATIONS=('P1','P2','P3')
DROP={'BLUE':'top left','GREEN':'bottom left','RED':'bottom right'}
PLACES=STATIONS+tuple(DROP)
URL='http://127.0.0.1:8080/video'
def require(ok, message):
    if not ok: raise RuntimeError(message)

def save(cfg,changed=True):
    if changed:
        cfg.pop('hover_v3',None)
        cfg.pop('trial_v3',None)
        cfg.pop('hover_ok',None)
        cfg.pop('trial_ok',None)
    backup=FILE.with_suffix('.before_v3.json')
    if FILE.exists() and not backup.exists():backup.write_bytes(FILE.read_bytes())
    tmp=FILE.with_suffix('.tmp')
    tmp.write_text(json.dumps(cfg,indent=2,allow_nan=False))
    tmp.replace(FILE)
    print('Saved',FILE)

def connect(args):
    global opener
    parsed=urlsplit(args.url)
    require(parsed.scheme in ('http','https') and parsed.hostname and not parsed.username and not parsed.password,'Use a phone /video URL without credentials')
    handlers=[req.ProxyHandler({}),NoRedirect()]
    if args.login:
        pm=req.HTTPPasswordMgrWithDefaultRealm()
        pm.add_password(None,args.url,input('IP Webcam username: '),getpass.getpass('Password: '))
        handlers.extend([req.HTTPDigestAuthHandler(pm),req.HTTPBasicAuthHandler(pm)])
    opener=req.build_opener(*handlers)

def classify(frame,p,r):
    # Sample only the centre of the marked cube top. Mixed and unsupported colours abstain.
    x,y=p
    crop=frame[y-r:y+r+1,x-r:x+r+1]
    require(crop.shape[:2]==(2*r+1,2*r+1),'Station outside frame')
    h,s,v=cv2.split(cv2.cvtColor(crop,cv2.COLOR_BGR2HSV))
    bright=(s>=75)&(v>=45)
    votes={'BLUE':(h>=93)&(h<=135),'GREEN':(h>=36)&(h<=89),'RED':(h<=12)|(h>=165)}
    score={c:float(np.mean(mask&bright)) for c,mask in votes.items()}
    best=max(score,key=score.get)
    if score[best]>=.70: return best
    if np.mean((s<60)&(v>95))>=.85: return 'EMPTY'
    return '?'

def radius(frame):
    return max(5,round(min(frame.shape[:2])/60))

def sample(frame,points):
    return tuple(classify(frame,p,radius(frame)) for p in points)

def describe(row):
    return '   '.join(f'{station}={c}' for station,c in zip(STATIONS,row))

def plan(row):
    require(len(row)==3 and all(c in DROP or c=='EMPTY' for c in row),'Unknown colour or obstruction')
    jobs=[(s,c) for s,c in zip(STATIONS,row) if c!='EMPTY']
    require(len(jobs)==len(set(c for s,c in jobs)),'Duplicate colour. Use one cube per colour.')
    return jobs

def scan(args,cfg,expected=None):
    # Only retry camera reads at HOME. Never retry a goal or pump call.
    for attempt in range(1,4):
        rows=deque(maxlen=20)
        try:
            with stream(args.url) as cap:
                start=time.monotonic()
                while time.monotonic()-start<16:
                    _,frame=cap.read()
                    if list(frame.shape[1::-1])!=cfg['size']:
                        raise ValueError('Resolution changed')
                    if time.monotonic()-start<3:continue
                    row=sample(frame,cfg['points'])
                    rows.append(row)
                    if len(rows)>=12 and '?' not in row and len(set(list(rows)[-12:]))==1:
                        print(describe(row),flush=True)
                        if expected is None or row==tuple(expected):return row
                        print('Expected',describe(expected))
                        break
        except (RuntimeError,OSError,http.client.HTTPException) as e:
            if 'HTTP 40' in str(e):raise
            print('Camera read failed',e)
        print('Scan',attempt,'of 3. No robot commands during camera retry.')
        if rows:report(frame,cfg['points'],list(rows))
        if attempt<3:time.sleep(1)
    raise RuntimeError('No matching stable scan. Inspect station_check image and physical scene. No move retried.')

def validate(cfg):
    poses=cfg.get('poses',{})
    require(len(cfg.get('points',[]))==3,'Run --camera-setup')
    for k in ('HOME',*PLACES):
        require(k in poses and len(poses[k])==4 and np.isfinite(poses[k]).all(),'Teach '+k)
    h=cfg.get('travel')
    require(h is not None and math.isfinite(h) and max(poses[k][2] for k in PLACES)<h<=poses['HOME'][2],
            'Use --teach to set a verified transit Z above each station and at or below HOME')
    for a,b in itertools.combinations(PLACES,2):
        require(math.dist(poses[a][:2],poses[b][:2])>=30,'Overlapping stations')
    return poses

PIVOT=None  # Historical bench waypoint omitted.
def approach(cfg,k):
    x,y,_,r=cfg['poses'][k]
    via=[('P3_VIA',PIVOT.copy())] if k=='P3' else []
    return via+[('ABOVE_'+k,[x,y,float(cfg['travel']),r])]

def route(cfg,src,dst):
    p=cfg['poses']
    first,last=approach(cfg,src),approach(cfg,dst)
    return (first+[('PICK',p[src]),('LIFT_PICK',first[-1][1])]+first[:-1][::-1]+
            [('VIA_HOME',p['HOME'])]+last+[('PLACE',p[dst]),('LIFT_PLACE',last[-1][1]),
            ('RETURN',p['HOME'])])

def screen(cfg):
    # Advisory planar model, zero tool bias. Controller limits and obstacles are separate.
    p=validate(cfg)
    require(cfg.get('size')==[1280,720] and cfg['points']==[[637,377],[650,291],[648,205]],
            'Station layout differs from the reviewed phone setup.')
    reference={'HOME':[150.01,0,100.05,0],'P1':[240.46,3.33,-26.10,.79],
               'P2':[169.41,-1.8,-23.59,-.61],'P3':[87.39,-.93,-24.07,-.61],
               'BLUE':[240.06,91.98,-27.35,20.96],'GREEN':[110.32,80.39,-22.67,36.08],
               'RED':[115.20,-73.04,-24.40,-32.37]}
    for k,v in reference.items():
        require(math.dist(p[k],v)<.1,'Changed pose '+k+'. Review route before use.')
    require(cfg['travel']==10.,'This version screens only absolute travel Z +10 mm.')
    minimum=180.
    for k in PLACES:
        prev=p['HOME']
        for label,target in approach(cfg,k)+[(k,p[k])]:
            n=max(1,math.ceil(math.dist(prev[:3],target[:3])))
            for x,y,z,r in np.linspace(prev,target,n+1):
                q=math.hypot(x,y)
                d=math.hypot(q,z)
                require(12<d<282,'Approximate reach failed at '+label)
                j=math.degrees(math.atan2(q,z)-math.acos((d*d+135**2-147**2)/(270*d)))
                require(j>0,'Approximate J2 screen failed at '+label)
                minimum=min(minimum,j)
            prev=target
    print('Estimated minimum J2 %.2f degrees. Approximation only, no collision check.'%minimum)
    print('Absolute Z +10 mm, P3 via',PIVOT,'both ways. Minimum lift %.2f mm.'%
          (10-max(p[k][2] for k in PLACES)))
    return p

def execute(start,route,use_pump,manual=False,check_only=False):
    import rclpy
    from dobot_msgs.srv import SuctionCupControl
    from rclpy.action import ActionClient
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    feedback_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
    from dobot_msgs.msg import DobotAlarmCodes
    from rclpy.executors import SingleThreadedExecutor
    
    from std_msgs.msg import Float64MultiArray
    from dobot_msgs.action import PointToPoint
    from action_msgs.msg import GoalStatus
    
    rclpy.init()
    node = rclpy.create_node('dobot_single_cycle')
    client = ActionClient(node, PointToPoint, '/PTP_action')
    pump = node.create_client(SuctionCupControl, '/dobot_suction_cup_service') if use_pump else None
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    fault = []
    counts = [0, 0]
    times = [0., 0.]
    latest = None
    
    def pose(msg):
        nonlocal latest
        if len(msg.data) != 4 or not all(map(math.isfinite, msg.data)):
            fault.append('Invalid pose')
            return
        x,y,z,r = msg.data
        latest = [1000*x,1000*y,1000*z,r]
        times[0] = time.monotonic()
        counts[0] += 1
    
    def alarm(msg):
        if len(msg.alarms_list) and not fault:
            fault.append('Alarm codes ' + str(list(msg.alarms_list)))
        times[1] = time.monotonic()
        counts[1] += 1
    
    monitor = False
    
    def spin():
        if monitor:
            for name, last in zip(('pose','alarm'),times):
                if time.monotonic()-last > 1.0:
                    raise RuntimeError(f'{name} feedback gap over 1 s. Counts {counts}')
        executor.spin_once(timeout_sec=0.05)
        if fault or not rclpy.ok():
            raise RuntimeError(str(fault or 'ROS stopped'))
    
    def check(expected):
        before = counts.copy()
        end = time.monotonic() + 5
        while True:
            spin()
            now = time.monotonic()
            n,m = [a-b for a,b in zip(counts,before)]
            if n >= 3 and m >= 2 and now-min(times) < 0.4:
                break
            if now > end:
                raise RuntimeError(f'Feedback timeout: pose={n}, alarms={m}, last receipt times={times}, now={now}')
        print('Reported XYZ mm, R degrees:', [round(v,3) for v in latest])
        if math.dist(latest[:3],expected[:3]) > 2 or abs(latest[3]-expected[3]) > 2:
            raise RuntimeError('Outside 2 mm / 2 degree check. Inspect before continuing.')
    
    def observe(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            spin()
    
    def wait(future, seconds):
        end = time.monotonic() + seconds
        while not future.done():
            spin()
            if time.monotonic() > end:
                raise RuntimeError('Action timeout')
        return future.result()
    
    def confirm(text, word, target):
        import termios
        if not sys.stdin.isatty(): raise RuntimeError('Interactive terminal required')
        termios.tcflush(sys.stdin,termios.TCIFLUSH)
        print(text, 'Type', word, 'within 30s to continue. Keep hands clear.',flush=True)
        deadline = time.monotonic()+30
        while not select.select([sys.stdin],[],[],0)[0]:
            spin()
            if time.monotonic()>deadline:
                raise RuntimeError('Operator timeout')
        if sys.stdin.readline().strip().upper()!=word:
            raise RuntimeError('Operator declined')
        check(target)
    
    def suction(on):
        req = SuctionCupControl.Request()
        req.enable_suction = on
        answer = wait(pump.call_async(req), 3)
        if not answer.success:
            raise RuntimeError('Suction service failed: '+answer.message)
        print('Suction service acknowledged',on,answer.message,flush=True)
    
    try:
        node.create_subscription(DobotAlarmCodes, '/dobot_alarms', alarm, feedback_qos)
        node.create_subscription(Float64MultiArray, '/dobot_pose_raw', pose, feedback_qos)
        check(start)
        monitor = True
        print('Checking HOME and live feedback for 5 seconds. Keep clear.', flush=True)
        observe(5)
        check(start)
        if use_pump and not pump.service_is_ready():
            raise RuntimeError('Suction service unavailable')
        if not client.server_is_ready():
            raise RuntimeError('PTP server unavailable')
        if not any('dobot_msgs/srv/EvaluatePTPTrajectory' in types for _,types in node.get_service_names_and_types()):
            raise RuntimeError('PTP validation service not visible')
        if check_only:
            print('HOME and feedback verified. No motion requested.')
            return
        if use_pump and manual:
            confirm('Check empty cup, pump OFF, taught contact heights and full route.', 'START', start)
        expected = start
        for i,(label,target) in enumerate(route,1):
            print(f'{i}/{len(route)} {label}', target, flush=True)
            if not use_pump:
                confirm('Verify clearance to '+label, 'MOVE', expected)
            if manual and label in ('PICK','PLACE'):
                confirm('Confirm alignment, taught depth and clear descent to '+label,'DOWN',expected)
            check(expected)
            goal = PointToPoint.Goal()
            goal.motion_type = 2
            goal.target_pose = target
            goal.velocity_ratio = 0.1
            goal.acceleration_ratio = 0.1
            handle = wait(client.send_goal_async(goal), 5)
            if not handle.accepted:
                raise RuntimeError('Goal rejected')
            result = wait(handle.get_result_async(), 60)
            if result.status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError('Goal failed, status ' + str(result.status))
            observe(0.3)
            check(target)
            expected = target
            if use_pump and label=='PICK':
                check(target)
                suction(True)
                observe(2)
                if manual: confirm('Cup sealed on object?', 'LIFT', target)
            elif use_pump and label=='LIFT_PICK':
                if manual: confirm('Object securely lifted?', 'TRANSFER', target)
            elif use_pump and label=='PLACE':
                if manual: confirm('Object supported at destination?', 'RELEASE', target)
                check(target)
                suction(False)
                observe(2)
                if manual: confirm('Cup detached?', 'RETRACT', target)
            elif label in ('PICK','PLACE'):
                observe(2)
        print('COMPLETE: goals succeeded and HOME feedback verified.')
    except (KeyboardInterrupt, Exception) as exc:
        if use_pump and not check_only:
            print('Pump state may be ON. No automatic release. Keep clear of load and follow lab recovery procedure.')
        print('No further commands. This does NOT halt an active move. Use physical stop if needed.', repr(exc))
        raise SystemExit(1)
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

def require_word(prompt,word):
    require(sys.stdin.isatty(),'Use a local interactive terminal')
    require(input(prompt+' Type '+word+' > ').strip().upper()==word,'Cancelled')

def run(args,cfg):
    cfg=cfg.copy()
    if cfg.get('travel') is None: cfg['travel']=10.
    p=screen(cfg)
    home=p['HOME']
    signature=json.dumps([cfg['poses'],cfg['points'],cfg['travel'],PIVOT,cfg.get('url')],sort_keys=True)
    file=FILE.with_name('sort_progress_v4.json')
    def write():
        tmp=file.with_suffix('.tmp')
        tmp.write_text(json.dumps(state,indent=2))
        tmp.replace(file)
    old=json.loads(file.read_text()) if file.exists() else None
    if old and old['phase']!='done' and not args.test:
        require(args.resume,'Unfinished batch. Use --resume --login only with unchanged scene.')
    if args.resume:
        require(old and old['signature']==signature and old['phase'] in ('ready','verify'),
                'No resumable HOME checkpoint. If interrupted during motion inspect robot and load manually.')
        state=old
        auto=state['auto']
    else:
        auto=args.auto
    require(cfg.get('hover_v3')==signature,'Missing matching v3 clearance. Stop and inspect configuration.')
    if auto:require(cfg.get('trial_v3')==signature,'Complete guided --start first.')
    execute(home,[],True,check_only=True)
    if args.resume:
        row=tuple(state['row'])
        require(set(row)==set(DROP) and len(row)==3 and state['index'] in range(3),'Invalid progress')
    else:
        row=scan(args,cfg)
        require(len(plan(row))==3,'Need one red, green and blue at the three marks.')
        state=dict(row=list(row),signature=signature,index=0,phase='ready',auto=auto)
    jobs=plan(row)
    def expected(n):return ('EMPTY',)*n+row[n:]
    n=state['index']
    pending=n+int(state['phase']=='verify')
    if args.resume:
        print('Resume at HOME. Check earlier drops visually',jobs[:pending])
        scan(args,cfg,expected(pending))
    for src,dst in jobs[pending:]:
        print(src,'->',dst,DROP[dst])
        for name,target in route(cfg,src,dst):print(' ',name,np.round(target,2))
    if args.test:return
    print('Physical session. Verify empty cup, pump OFF, clear routes, remaining drops empty and earlier drops correct.')
    print('No vacuum or drop sensor. Keep clear with physical stop ready. Ctrl+C cannot halt active movement.')
    require_word('Confirm scene and remaining plan.','RESUME' if args.resume else 'SORT')
    if not args.resume and not auto:
        cfg.pop('trial_v3',None)
        save(cfg,False)
    write()
    for i in range(n,3):
        src,dst=jobs[i]
        if state['phase']=='ready':
            scan(args,cfg,expected(i))
            state['phase']='in_motion'
            write()
            execute(home,route(cfg,src,dst),True,manual=not auto)
            state['phase']='verify'
            write()
        print('At HOME. Checking',src,'empty after',dst,'transfer. No repeat pickup.')
        scan(args,cfg,expected(i+1))
        if not auto or args.resume:
            require_word('Confirm '+dst+' cube deposited correctly, cup empty and clear.','VERIFIED')
        if i==2 and not auto:
            cfg['trial_v3']=signature
            save(cfg,False)
        state.update(index=i+1,phase='done' if i==2 else 'ready')
        write()
    print('Batch complete. Check all placements visually.')

def diagnose(args,cfg):
    """Show actual sampling windows. Neighbourhood results never drive motion."""
    pts=cfg.get('points',[])
    require(len(pts)==3,'Missing station centres')
    rows=[]
    with stream(args.url) as cap:
        t0=time.monotonic()
        while time.monotonic()-t0<25:
            _,frame=cap.read()
            require(list(frame.shape[1::-1])==cfg['size'],'Resolution changed')
            if time.monotonic()-t0<3: continue
            rows.append(sample(frame,pts))
            if len(rows)>=20: break
    require(len(rows)==20,'Insufficient phone frames')
    report(frame,pts,rows)

def report(frame,pts,rows):
    from collections import Counter
    r=radius(frame)
    out=frame.copy()
    h,w=out.shape[:2]
    print('Camera only. White boxes = saved samples. Cyan dots = nearby colour evidence only.')
    for i,(x,y) in enumerate(pts):
        hist=Counter(row[i] for row in rows)
        patch=frame[y-r:y+r+1,x-r:x+r+1]
        hsv=cv2.cvtColor(patch,cv2.COLOR_BGR2HSV)
        light=float(np.mean((hsv[:,:,1]<60)&(hsv[:,:,2]>95)))
        limit=int(min(3*r,min(math.dist((x,y),q) for j,q in enumerate(pts) if i!=j)*.43))
        candidates=[]
        for dy in range(-limit,limit+1,3):
            for dx in range(-limit,limit+1,3):
                a,b=x+dx,y+dy
                if math.hypot(dx,dy)>limit or not (r<=a<w-r and r<=b<h-r): continue
                c=classify(frame,(a,b),r)
                if c in DROP: candidates.append((dx*dx+dy*dy,c,a,b))
        nearby='none'
        if candidates:
            _,c,a,b=min(candidates)
            nearby=f'{c} at ({a},{b})'
            cv2.circle(out,(a,b),4,(255,255,0),-1)
        text=f'{STATIONS[i]} {rows[-1][i]}'
        print(STATIONS[i],(x,y),dict(hist),f'last light/neutral {light:.0%}, nearby {nearby}')
        for col,th in [((0,0,0),3),((255,255,255),1)]:
            cv2.rectangle(out,(x-r,y-r),(x+r,y+r),col,th)
            cv2.putText(out,text,(max(0,x-140),max(20,y)),0,.52,col,th,cv2.LINE_AA)
    dest=FILE.parent/datetime.now().strftime('station_check_%Y%m%d_%H%M%S_%f.png')
    require(cv2.imwrite(str(dest),out),'Could not save image')
    print('Saved',dest)
    if len(set(rows))==1 and set(rows[-1])==set(DROP):
        print('Three stable colours. Verify station labels against the actual cubes.')
    else:
        print('Incomplete or unstable readings. Inspect the saved image before using the robot.')


def main():
    raise SystemExit("Reference only: motion is not enabled in this copy.")
    import os
    ap=argparse.ArgumentParser(description='Fixed phone RGB sorter. Use existing v3 station file.')
    g=ap.add_mutually_exclusive_group(required=True)
    for k in ['start','auto','resume','diagnose','test']:
        g.add_argument('--'+k,action='store_true')
    ap.add_argument('--login',action='store_true')
    args=ap.parse_args()
    with open(Path.home()/'.four_bin_sort.lock','a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        cfg=json.loads(FILE.read_text())
        args.url=cfg['url']
        connect(args)
        if args.diagnose:return diagnose(args,cfg)
        require(os.environ.get('MAGICIAN_TOOL')=='suction_cup','Set MAGICIAN_TOOL=suction_cup and check tool.')
        run(args,cfg)

if __name__=='__main__':
    try:main()
    except (KeyboardInterrupt,EOFError,RuntimeError,ValueError,OSError,cv2.error,subprocess.TimeoutExpired) as exc:
        raise SystemExit('Stopped. '+str(exc))
