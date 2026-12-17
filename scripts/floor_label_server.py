#!/usr/bin/env python3
"""Label floor-line points by hand: real foot (red) or reflection / floor tape (blue).

    python3 scripts/floor_label_server.py [--port 8765]     then open http://localhost:8765

Shows the nano's saved school photos whose colour-edge floor line has points well in front
of the mapped walls (where reflections and tape show up), with every floor-line point drawn.
Drag a box over points to mark them blue (reflection / tape); shift+drag to make them red
again. Labels are saved on every change to captures/floor-model/labels.json.
"""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import sys

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import floor_model as fm  # noqa: E402

OUT = fm.ROOT / 'captures/floor-model/labels.json'
MAX_FRAMES = 60
LIVE = fm.ROOT / 'captures/floor-model/live'      # live captures (scratchpad rec2.py)

PAGE = r'''<!doctype html><html><head><meta charset="utf-8"><title>바닥선 라벨</title>
<style>body{font-family:sans-serif;margin:12px;background:#222;color:#eee}
#c{cursor:crosshair;border:1px solid #555;max-width:100%}button{font-size:16px;margin:4px;padding:6px 14px}
.k{color:#8cf}</style></head><body>
<div><button id=prev>◀ 이전</button><span id=info></span><button id=next>다음 ▶</button>
<button id=all>이 사진 전부 빨강</button></div>
<p>점 클릭 = 색 바꾸기. 드래그로 점을 감싸면 <b style="color:#59f">파랑 = 반사·바닥 테이프(가짜)</b>.
<span class=k>Shift+드래그</span> = 다시 <b style="color:#f55">빨강 = 진짜 벽·물체 밑</b>. 자동 저장.</p>
<canvas id=c></canvas>
<script>
let frames=[],k=0,img=new Image(),drag=null;const c=document.getElementById('c'),g=c.getContext('2d');
async function load(){frames=await (await fetch('/frames')).json();show()}
function show(){const f=frames[k];img.onload=draw;img.src='/img?i='+k;
 document.getElementById('info').textContent=` ${k+1} / ${frames.length}  ${f.name}  (파랑 ${f.fake.filter(x=>x).length}/${f.pts.length}) `}
function draw(){c.width=img.width;c.height=img.height;g.drawImage(img,0,0);const f=frames[k];
 f.pts.forEach((p,i)=>{g.fillStyle=f.fake[i]?'#39f':'#f33';g.beginPath();g.arc(p[0],p[1],4,0,7);g.fill()});
 if(drag){g.strokeStyle=drag.s?'#f33':'#39f';g.lineWidth=2;g.strokeRect(drag.x0,drag.y0,drag.x1-drag.x0,drag.y1-drag.y0)}}
function xy(e){const r=c.getBoundingClientRect();return[(e.clientX-r.left)*c.width/r.width,(e.clientY-r.top)*c.height/r.height]}
c.onmousedown=e=>{const[x,y]=xy(e);drag={x0:x,y0:y,x1:x,y1:y,s:e.shiftKey}};
c.onmousemove=e=>{if(!drag)return;[drag.x1,drag.y1]=xy(e);draw()};
c.onmouseup=async e=>{if(!drag)return;const f=frames[k],a=Math.min(drag.x0,drag.x1),b=Math.max(drag.x0,drag.x1),
 u=Math.min(drag.y0,drag.y1),v=Math.max(drag.y0,drag.y1);
 if(b-a<6&&v-u<6){f.pts.forEach((p,i)=>{if(Math.hypot(p[0]-drag.x0,p[1]-drag.y0)<12)f.fake[i]=!f.fake[i]})}
 else f.pts.forEach((p,i)=>{if(p[0]>=a&&p[0]<=b&&p[1]>=u&&p[1]<=v)f.fake[i]=!drag.s});drag=null;save();show()};
async function save(){await fetch('/save',{method:'POST',body:JSON.stringify(frames)})}
document.getElementById('prev').onclick=()=>{k=Math.max(0,k-1);show()};
document.getElementById('next').onclick=()=>{k=Math.min(frames.length-1,k+1);show()};
document.getElementById('all').onclick=()=>{frames[k].fake=frames[k].pts.map(()=>false);save();show()};
document.onkeydown=e=>{if(e.key=='ArrowRight')document.getElementById('next').click();if(e.key=='ArrowLeft')document.getElementById('prev').click()};
load();
</script></body></html>'''


def build_frames(date, done, since=None, folder=None):
    infos = fm.load_infos()
    rect = fm.Rect(infos)
    p = np.asarray(infos['left']['p']).reshape(3, 4)
    walls = json.load(open(fm.WALLS))['walls']
    stereo = fm.Stereo(infos)
    na = stereo.na
    scored = []
    for path, pose, _ in ([] if since or folder else fm.frame_records(dates=(date,))):
        if str(path) in done:
            continue
        color = rect('left', cv2.imread(str(path)))
        line = na.floor_line(color, infos['left']['p'], fm.CAMERA_HEIGHT_M, fm.PITCH_DEG,
                             stereo.geo['baseline'] / 2)
        if not line:
            continue
        wr = fm.wall_foot_rows(pose, walls, p, color.shape)
        pts = [(int(q[0]), int(q[1])) for q in line]
        ahead = sum(1 for u, v in pts if wr[min(u, len(wr) - 1)] < 0 or v > wr[min(u, len(wr) - 1)] + 20)
        scored.append((ahead, str(path), pts))
    stamp = date.replace('-', '')
    live = [q for q in sorted(LIVE.glob('*-left.jpg')) if str(q) not in done and
            __import__('time').strftime('%Y%m%d', __import__('time').localtime(q.stat().st_mtime)) == stamp]
    if since:                                         # one recording only (live-HHMMSS-...)
        live = [q for q in live if q.name[5:11] >= since]
    if folder:                                        # the Nano's own mark/blocked frames
        live = [q for q in sorted(Path(folder).glob('*-left.jpg')) if str(q) not in done]
        since = since or 'folder'
    room = MAX_FRAMES if since else MAX_FRAMES // 2
    live = live[::max(1, -(-len(live) // room))]      # spread over the run
    scored.sort(key=lambda s: -s[0])
    scored = scored[:MAX_FRAMES - len(live[:room])]
    for path in live[:room]:              # photos taken on purpose: always shown
        color = rect('left', cv2.imread(str(path)))
        line = na.floor_line(color, infos['left']['p'], fm.CAMERA_HEIGHT_M, fm.PITCH_DEG,
                             stereo.geo['baseline'] / 2)
        if line:
            scored.append((10 ** 6, str(path), [(int(q[0]), int(q[1])) for q in line]))
    scored.sort(key=lambda s: -s[0])
    picked = sorted(scored[:MAX_FRAMES], key=lambda s: (-(s[0] >= 10 ** 6), s[1]))
    return [dict(path=s[1], name=Path(s[1]).parent.name[-6:] + '/' + Path(s[1]).name[:16], pts=s[2],
                 fake=[False] * len(s[2])) for s in picked], rect


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8765)
    ap.add_argument('--date', default=__import__('time').strftime('%Y-%m-%d'), help='photos of this day')
    ap.add_argument('--since', help='only live captures from this time on (HHMMSS)')
    ap.add_argument('--dir', help="a folder of the Nano's frames (mark-*-left.jpg) instead")
    args = ap.parse_args()
    old = {f['path']: f for f in json.load(open(OUT))} if OUT.exists() else {}
    done = {k for k, f in old.items() if any(f['fake'])}   # labelled before: not shown again
    frames, rect = build_frames(args.date, done, args.since, args.dir)
    if old:                                           # keep earlier labels
        for f in frames:
            if f['path'] in old and len(old[f['path']]['fake']) == len(f['pts']):
                f['fake'] = old[f['path']]['fake']
    OUT.parent.mkdir(parents=True, exist_ok=True)
    images = {}

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def send(self, body, kind):
            self.send_response(200)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == '/frames':
                self.send(json.dumps(frames).encode(), 'application/json')
            elif self.path.startswith('/img?i='):
                i = int(self.path.split('=')[1])
                if i not in images:
                    images[i] = cv2.imencode('.jpg', rect('left', cv2.imread(frames[i]['path'])))[1].tobytes()
                self.send(images[i], 'image/jpeg')
            else:
                self.send(PAGE.encode(), 'text/html; charset=utf-8')

        def do_POST(self):
            data = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
            for f, d in zip(frames, data):
                f['fake'] = d['fake']
            mine = {f['path'] for f in frames}
            json.dump([f for k, f in old.items() if k not in mine] + frames, open(OUT, 'w'))
            self.send(b'ok', 'text/plain')

    print('%d frames; open http://localhost:%d' % (len(frames), args.port), flush=True)
    ThreadingHTTPServer(('127.0.0.1', args.port), H).serve_forever()


if __name__ == '__main__':
    main()
