from client import call,BASE
import json,sys
for a in json.loads(sys.argv[1]):
 print('REQUEST',json.dumps(a),flush=True)
 try:
  o=call(**a)
  if 'grasp_position_m' in o:print(json.dumps({k:o[k] for k in ['time_s','phase','grasp_position_m','finger_q_m','complete_tool_contact_load','finger_contact_sides']}),flush=True)
  else:print(json.dumps(o),flush=True)
 except Exception as e:print(str(e),flush=True);raise
