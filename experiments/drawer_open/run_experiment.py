"""Reproduce exploration, identification, freeze and new-action validation in a fresh run."""
from pathlib import Path
import argparse,os,subprocess,sys,time,socket,json

def main():
 parser=argparse.ArgumentParser(description=__doc__)
 parser.add_argument('--output',type=Path,required=True)
 parser.add_argument('--port',type=int,default=8769)
 parser.add_argument('--media',action='store_true',help='Also create diagnostic figures and HD videos (ffmpeg required).')
 args=parser.parse_args();output=args.output.resolve()
 if output.exists() and any(output.iterdir()):parser.error('Output must be empty; reference data will never be overwritten.')
 with socket.socket() as sock:
  if sock.connect_ex(('127.0.0.1',args.port))==0:parser.error('Port is already in use; choose another --port.')
 output.mkdir(parents=True,exist_ok=True)
 os.environ['DRAWER_RUN_DIR']=str(output);os.environ['DRAWER_PORT']=str(args.port)
 from client import call
 code=Path(__file__).resolve().parent
 def script(name,*extra):subprocess.run([sys.executable,str(code/name),*extra],check=True,env=os.environ.copy())
 def act(kind,duration,label,**kw):
  call('act',kind=kind,duration_s=duration,label=label,**kw)
  print(label,flush=True)
 def cam(label):call('camera',label=label)
 R=[[0,-1,0],[0,0,-1],[1,0,0]]
 with (output/'service.log').open('w') as logfile:
  service=subprocess.Popen([sys.executable,'-u',str(code/'service/server.py')],stdout=logfile,stderr=subprocess.STDOUT,env=os.environ.copy())
  try:
   for _ in range(100):
    if service.poll() is not None:raise RuntimeError('Simulator failed; see service.log')
    try:call('observe');break
    except OSError:time.sleep(.1)
   else:raise RuntimeError('Simulator startup timed out')
   act('move',3,'approach_from_rgbd',position_world_m=[.40,.05,.84],rotation_world=R);cam('pregrasp')
   act('gripper',.4,'open_fingers',target_m=.015)
   act('move',2,'insert_around_handle',position_world_m=[.542,.05,.84],rotation_world=R);cam('handle_insert')
   act('gripper',.6,'grasp_handle',target_m=-.02);cam('grasped')
   for F,duration,label,picture in [([-2,0,0],.6,'probe_pull_2N','after_probe_pull'),([0,1.5,0],.4,'probe_lateral_1p5N','after_probe_lateral'),([-3,0,0],.8,'pull_3N','after_pull_3N')]:
    act('force',duration,label,force_world_N=F);cam(picture)
   for letter in 'abc':act('force',1,'explore_pull4_'+letter,force_world_N=[-4,0,0]);cam('open_'+letter)
   script('collect_dynamics.py','train');script('fit_dynamics.py')
   for F,duration,label,picture in [([3,0,0],1,'explore_closed_end_a','closed_end_a'),([3,0,0],.6,'explore_closed_end_b','closed_end_b'),([0,0,0],.6,'unload_closed_end','closed_unloaded')]:
    act('force',duration,label,force_world_N=F);cam(picture)
   script('build_twin.py') # Hashes and thresholds are fixed before the held-out commands.
   script('collect_dynamics.py','heldout')
  finally:
   service.terminate()
   try:service.wait(timeout=10)
   except subprocess.TimeoutExpired:service.kill();service.wait()
 script('validate_force.py');script('validate_robot.py')
 for name in ['heldout_force_metrics.json','heldout_robot_metrics.json']:
  metrics=json.loads((output/'analysis'/name).read_text())
  if not metrics['pass']:raise RuntimeError('Frozen validation failed: '+name)
 if args.media:script('render_and_report.py');script('make_media.py')
 print('Completed:',output,flush=True)
 # This driver reproduces the recorded sensor-based experiment; it is not a new blind exploration policy.
if __name__=='__main__':main()
