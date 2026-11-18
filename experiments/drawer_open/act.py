from client import call,BASE
import json,sys
req=json.loads(sys.argv[1]);out=call(**req)
if 'grasp_position_m' in out:
 print(json.dumps({k:out[k] for k in ['time_s','phase','grasp_position_m','grasp_rotation','finger_q_m','complete_tool_contact_load','finger_contact_sides']},indent=2))
else:print(json.dumps(out,indent=2))
