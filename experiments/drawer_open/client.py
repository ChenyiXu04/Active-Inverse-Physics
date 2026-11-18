import json,urllib.request,sys
from pathlib import Path
from config import BASE, PORT
def call(request,**kwargs):
 data=json.dumps(dict(request=request,**kwargs)).encode()
 res=json.load(urllib.request.urlopen(urllib.request.Request(f'http://127.0.0.1:{PORT}',data=data,headers={'Content-Type':'application/json'}),timeout=600))
 if not res['ok']:raise RuntimeError(json.dumps(res))
 return res['result']
if __name__=='__main__':print(json.dumps(call(**json.loads(sys.argv[1])),indent=2))
