"""Display frames and matching onboard lane estimates from the USB adapter."""
import argparse
import json
import time

import cv2
import numpy as np
import serial


def receive(port):
    port.write(b"VIEW\n")
    deadline = time.monotonic() + 4
    while time.monotonic() < deadline:
        header = port.readline()
        if header.startswith((b"CAMERA_ERROR", b"VIEW_ERROR")):
            raise RuntimeError(header.decode().strip())
        if header.startswith(b"VIEW "):
            _, count, metadata = header.split(b" ", 2)
            size = int(count)
            if not 0 < size <= 100000:
                raise RuntimeError("Invalid preview frame length.")
            payload = port.read(size)
            if len(payload) != size:
                raise RuntimeError("Incomplete camera frame. Reopen the preview.")
            frame = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                raise RuntimeError("Could not decode the camera frame.")
            return frame, json.loads(metadata)
    raise RuntimeError("No preview response. Upload the firmware with VIEW support first.")


def trace(frame):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    h,w = gray.shape
    mask = (gray < np.clip(np.median(gray)*.62,45,115)).astype(np.uint8)
    n,labels,stats,_ = cv2.connectedComponentsWithStats(mask)
    tracks = []
    for k in range(1,n):
        if stats[k,3] < h*.18:
            continue
        ys,xs = np.where(labels==k)
        rows = {}
        for y in np.unique(ys):
            x = xs[ys==y]
            if 2 <= x.size <= w*.09 and x[-1]-x[0] < w*.10 and x[0]>0 and x[-1]<w-1:
                rows[int(y)] = float(np.mean(x))
        if len(rows)<h*.17:
            continue
        p = np.polyfit(list(rows),list(rows.values()),2)
        good = {y:x for y,x in rows.items() if abs(np.polyval(p,y)-x)<3}
        if len(good)>=h*.17:
            tracks.append(good)
    best = None
    for l in tracks:
        for r in tracks:
            common = sorted(y for y in l.keys() & r.keys() if l[y]<w/2<r[y] and r[y]-l[y]>w*.22)
            if len(common)>=h*.14 and (best is None or len(common)>len(best[2])):
                best = l,r,common
    return best

def pixel_view(frame):
    pair = trace(frame)
    image = cv2.resize(frame,None,fx=4,fy=4)
    if pair is None:
        message = "No reliable lane pair"
    else:
        left,right,rows = pair
        y = rows[int(.75*len(rows))]
        cx = image.shape[1]//2
        cy = 4*y+2
        cv2.line(image,(cx,0),(cx,image.shape[0]-1),(255,255,255),1)
        for track,color in [(left,(255,210,40)),(right,(30,180,255))]:
            pts = np.array([(round(x*4+2),4*j+2) for j,x in sorted(track.items())],np.int32)
            cv2.polylines(image,[pts],False,color,3,cv2.LINE_AA)
            edge = round(track[y]*4+2)
            cv2.arrowedLine(image,(cx,cy),(edge,cy),color,3,tipLength=.07)
            label = f"{abs(edge-cx)/4:.1f} px"
            for ink,t in [((0,0,0),5),(color,2)]:
                cv2.putText(image,label,((edge+cx)//2-44,cy-12),0,.68,ink,t,cv2.LINE_AA)
        message = "From image center | pixels only"
    image = cv2.copyMakeBorder(image,0,35,0,0,cv2.BORDER_CONSTANT)
    cv2.putText(image,message,(10,image.shape[0]-10),0,.7,(255,255,255),1)
    return image


from pathlib import Path
calfile = Path(__file__).with_name("a4_ground.npy")
ground = np.float32([[-14.85,0],[14.85,0],[14.85,21],[-14.85,21]])
names = ["near left","near right","far right","far left"]

def calibration(points):
    a = np.float32(points)
    if not cv2.isContourConvex(a) or cv2.contourArea(a)<12000 or not (
        a[0,0]<a[1,0] and a[3,0]<a[2,0] and min(a[:2,1])>max(a[2:,1])):
        return None
    return cv2.getPerspectiveTransform(a,ground)

def project(points,M):
    return cv2.perspectiveTransform(np.float32([points]),M)[0]

def measured(frame,M):
    im = cv2.resize(frame,(640,480))
    pair = trace(frame)
    msg = "Both visible, no shared depth (2-35 cm)" if pair else "Cannot trace both lane stripes"
    if pair:
        colors = [(255,210,40),(30,180,255)]
        paths = []
        for track,color in zip(pair[:2],colors):
            pts = np.float32([(4*x+1.5,4*y+1.5) for y,x in sorted(track.items())])
            cv2.polylines(im,[pts.astype(np.int32)],False,color,3)
            paths.append(project(pts,M))
        inv = np.linalg.inv(M)
        axis = project([[0,0],[0,35]],inv)
        cv2.line(im,*axis.astype(int),(255,255,255),2)
        for depth in sorted(range(2,36),key=lambda d:abs(d-30)):
            xs = []
            for path in paths:
                for (x,y),(u,v) in zip(path,path[1:]):
                    if min(y,v)<=depth<=max(y,v) and 0<abs(y-v)<3:
                        xs.append(x+(u-x)*(depth-y)/(v-y))
                        break
            if len(xs)==2 and -35<xs[0]<0<xs[1]<35:
                a,c,b = project([[xs[0],depth],[0,depth],[xs[1],depth]],inv).round().astype(int)
                for edge,color in zip([a,b],colors):
                    cv2.arrowedLine(im,c,edge,color,3,tipLength=.08)
                msg = f"Est. L {-xs[0]:.1f} cm   R {xs[1]:.1f} cm  |  Depth {depth} cm"
                break
    return im,msg

def run(port,title):
    M = np.load(calfile) if calfile.exists() else None
    points = []
    frozen = None
    scale = 1.
    def click(event,x,y,flags,param):
        if frozen is None: return
        if event==cv2.EVENT_RBUTTONDOWN and points: points.pop()
        if event==cv2.EVENT_LBUTTONDOWN and len(points)<4 and y<480:
            points.append((x,y))
    cv2.namedWindow(title,cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(title,click)
    first=True
    while True:
        if frozen is None:
            frame,_ = receive(port)
            if first:
                print("Live preview ready",flush=True)
                first=False
            if M is None:
                im = pixel_view(frame)[:480]
                msg = "Pixels only   |   C  Freeze for A4 calibration"
            else:
                im,msg = measured(frame,M)
            hint = "C  Calibrate     +/-  Resize     Q  Quit"
        else:
            im = frozen.copy()
            for i,pt in enumerate(points):
                cv2.circle(im,pt,5,(0,240,255),2)
                cv2.putText(im,str(i+1),(pt[0]+5,max(20,pt[1]-6)),0,.6,(0,240,255),2)
            if points: cv2.polylines(im,[np.int32(points)],len(points)==4,(0,230,255),1)
            msg = f"Click {len(points)+1}/4   {names[len(points)]}" if len(points)<4 else (
                "Enter  Save A4 calibration" if calibration(points) is not None else "Invalid corners - press R to retry")
            hint = "Right click  Undo    R  Reset    Esc  Back to live"
        im=cv2.copyMakeBorder(im,0,70,0,0,cv2.BORDER_CONSTANT)
        for y,s in [(508,msg),(537,hint)]:
            cv2.putText(im,s,(10,y),0,.61,(255,255,255),1,cv2.LINE_AA)
        cv2.imshow(title,im if frozen is not None else cv2.resize(im,None,fx=scale,fy=scale))
        k=cv2.waitKey(25)&255
        if k==ord('q') or cv2.getWindowProperty(title,cv2.WND_PROP_VISIBLE)<1: break
        if frozen is None:
            if k in (67,99):
                frozen=cv2.resize(frame,(640,480))
                points.clear()
            elif k==45: scale=max(.5,scale-.125)
            elif k in (43,61): scale=min(2.,scale+.125)
            elif k==27: break
        elif k==27: frozen=None
        elif k in (82,114): points.clear()
        elif k in (10,13) and len(points)==4:
            candidate=calibration(points)
            if candidate is not None:
                np.save(calfile,candidate)
                M=candidate
                frozen=None


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("port", nargs="?", default="COM6")
    args = parser.parse_args()
    title = "Onboard lane camera | Q to close"
    try:
        from serial.tools import list_ports
        while args.port.upper() not in {p.device.upper() for p in list_ports.comports()}:
            screen = np.full((360,640,3),28,np.uint8)
            cv2.putText(screen,"Waiting for ESP32-S3 on "+args.port,(38,165),0,.9,(255,255,255),2)
            cv2.putText(screen,"Connect USB data cable   |   Q to exit",(38,213),0,.65,(255,210,60),1)
            cv2.imshow(title,screen)
            if cv2.waitKey(400) & 255 in (27,113) or cv2.getWindowProperty(title,0)<0 or cv2.getWindowProperty(title,cv2.WND_PROP_VISIBLE)<1:
                raise SystemExit
        with serial.Serial(args.port, 115200, timeout=2) as port:
            time.sleep(2)
            port.reset_input_buffer()
            run(port,title)
    finally:
        cv2.destroyAllWindows()


