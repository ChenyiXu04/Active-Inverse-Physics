from client import BASE
from PIL import Image,ImageDraw,ImageFont
import json,numpy as np,subprocess
try:
 font=ImageFont.truetype('DejaVuSans.ttf',22)
except OSError:
 font=ImageFont.load_default(size=22)
records=[json.loads(l) for l in (BASE/'observations/frames.jsonl').read_text().splitlines()];times=np.array([r['time_s'] for r in records])

def encoder(path,size):
 return subprocess.Popen(['ffmpeg','-y','-v','error','-f','rawvideo','-pix_fmt','rgb24','-s',size,'-r','10','-i','-','-an','-c:v','libx264','-preset','fast','-crf','19','-pix_fmt','yuv420p','-movflags','+faststart',str(path)],stdin=subprocess.PIPE)
def banner(im,text):
 d=ImageDraw.Draw(im);d.rectangle([0,0,im.width,48],fill='#132536');d.text((18,12),text,font=font,fill='white');return im
proc=encoder(BASE/'report/astribot_head_exploration_HD.mp4','1280x720')
for t in np.arange(0,29,.1):
 r=records[np.argmin(np.abs(times-t))];im=Image.open(BASE/f"media/frame_{r['frame']:06}.jpg").convert('RGB');banner(im,f"A | Astribot head camera | t={t:04.1f}s | {r['phase']}");proc.stdin.write(im.tobytes())
proc.stdin.close();assert proc.wait()==0
rows=json.loads((BASE/'analysis/heldout_camera_dynamics.json').read_text());rb=json.loads((BASE/'twin/robot_validation/predictions.json').read_text());t0=rows[0]['camera']['time_s'];bframes=sorted((BASE/'twin/robot_validation/frames').glob('frame_*.jpg'))
proc=encoder(BASE/'report/astribot_AB_same_commands_HD.mp4','2560x720')
for i in range(60):
 t=i*.1;r=records[np.argmin(np.abs(times-(t0+t)))];a=Image.open(BASE/f"media/frame_{r['frame']:06}.jpg").convert('RGB');b=Image.open(bframes[i]).convert('RGB')
 banner(a,f"A | Original drawer | head camera | t={t:.1f}s");banner(b,f"B | Independent twin | same Astribot commands | t={t:.1f}s")
 im=Image.new('RGB',(2560,720));im.paste(a,(0,0));im.paste(b,(1280,0));proc.stdin.write(im.tobytes())
 if i==20:im.save(BASE/'report/AB_video_preview.jpg',quality=94)
proc.stdin.close();assert proc.wait()==0
print('HD exploration and A/B videos encoded.')
