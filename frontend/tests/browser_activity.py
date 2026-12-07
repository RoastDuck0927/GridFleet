import json,os,time
from playwright.sync_api import sync_playwright
base=os.environ.get('GRIDFLEET_BASE_URL')
if not base or os.environ.get('GRIDFLEET_ALLOW_TEST_RUNS')!='1':raise SystemExit('An isolated service and explicit test-run flag are required')
warehouse={'schemaVersion':1,'rows':8,'cols':12,'cellSizeMeters':1,'grid':['IAAAAAAAAAAO','ASSSSSSSSSSA','AAAAAAAAAAAA','ASSSSSSSSSSA','AAAAAAAAAAAA','ASSSSSSSSSSA','AAAAAAAAAAAA','IAAAACAAAAAO'],'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},{'id':'in2','row':7,'col':0,'type':'INBOUND'},{'id':'out1','row':0,'col':11,'type':'OUTBOUND'},{'id':'out2','row':7,'col':11,'type':'OUTBOUND'},{'id':'ch','row':7,'col':5,'type':'CHARGING'}]}
with sync_playwright() as p:
 browser=p.chromium.launch(headless=True,args=['--enable-webgl','--ignore-gpu-blocklist'])
 page=browser.new_page(viewport={'width':1440,'height':960});errors=[];frames=[]
 page.on('pageerror',lambda error:errors.append(str(error)))
 def websocket(ws):
  def record(payload):
   try:
    data=json.loads(payload)
    if data.get('type')=='ACTIVITY':frames.append(data)
   except (ValueError,TypeError):pass
  ws.on('framereceived',record)
 page.on('websocket',websocket)
 generated=page.request.post(base+'/api/workloads/generate',data={'map':warehouse,'options':{'seed':1,'initial_count':4,'inbound_count':1000}},timeout=120000)
 assert generated.ok,generated.text()
 created=page.request.post(base+'/api/runs',data={'map':warehouse,'workload':generated.json()['workload'],'config':{'robot_count':16,'seed':1}},timeout=120000)
 assert created.ok,created.text();run_id=created.json()['runId']
 page.goto(base,wait_until='networkidle',timeout=30000)
 page.get_by_label('运行速度').select_option('headless',timeout=30000)
 page.get_by_role('button',name='开始',exact=True).wait_for(state='visible',timeout=30000)
 page.wait_for_function("() => ![...document.querySelectorAll('button')].find(b=>b.textContent.trim()==='开始')?.disabled",timeout=30000)
 page.get_by_role('button',name='开始',exact=True).click(timeout=30000)
 status=page.locator('.command-pending[role="status"]');status.wait_for(state='visible',timeout=150000)
 text=status.inner_text();assert '正在计算当前事件批次' in text and '暂停或停止' in text,text
 assert any(f.get('payload',{}).get('computing') is True and f['payload']['elapsedSeconds']>=1 for f in frames),frames
 page.get_by_role('button',name='EN',exact=True).click()
 assert 'Computing the current event batch' in status.inner_text()
 page.get_by_role('button',name='中文',exact=True).click()
 page.get_by_role('button',name='暂停',exact=True).click(timeout=30000)
 page.get_by_text('命令处理中…').wait_for(timeout=30000)
 page.screenshot(path='/tmp/gridfleet-activity-real.png',full_page=True)
 page.wait_for_function("() => ![...document.querySelectorAll('button')].find(b=>b.textContent.trim()==='继续')?.disabled",timeout=180000)
 status.wait_for(state='hidden',timeout=30000)
 page.get_by_role('button',name='停止',exact=True).click(timeout=30000)
 page.wait_for_function("() => [...document.querySelectorAll('button')].find(b=>b.textContent.trim()==='停止')?.disabled",timeout=60000)
 assert not errors,errors
 print(json.dumps({'runId':run_id,'statusText':text,'actualActivityFrames':len(frames),'pendingPauseShown':True,'pageErrors':errors},ensure_ascii=False))
 browser.close()
