"""Test generator controls against a real isolated GridFleet service."""
import json,os,zipfile
from playwright.sync_api import sync_playwright
base=os.environ['GRIDFLEET_BASE_URL']
warehouse={'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},{'id':'in2','row':4,'col':0,'type':'INBOUND'},{'id':'out1','row':0,'col':6,'type':'OUTBOUND'},{'id':'out2','row':4,'col':6,'type':'OUTBOUND'},{'id':'ch','row':4,'col':3,'type':'CHARGING'}]}
with sync_playwright() as p:
 browser=p.chromium.launch(headless=True,args=['--enable-webgl','--ignore-gpu-blocklist']);page=browser.new_page(viewport={'width':1440,'height':960});errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
 page.goto(base,wait_until='networkidle');page.locator('input[type=file]').nth(0).set_input_files({'name':'map.json','mimeType':'application/json','buffer':json.dumps(warehouse).encode()});page.get_by_text('地图已校验。').wait_for()
 with page.expect_download() as template:page.get_by_role('link',name='下载 Excel 模板').click()
 assert zipfile.is_zipfile(template.value.path())
 page.get_by_label('初始库存率').fill('0.4');page.get_by_label('新增货物').fill('3');page.get_by_label('随机种子').fill('7')
 page.get_by_text('工作计划生成参数（JSON）').click();params=page.get_by_label('工作计划生成参数',exact=True)
 params.fill(json.dumps({'interval_seconds':11,'storage_seconds':7,'inbound_port_weights':{'in1':0,'in2':1},'outbound_port_weights':{'out1':1,'out2':0}}))
 def generate():
  with page.expect_response(lambda r:'/api/workloads/generate' in r.url) as response:page.get_by_role('button',name='生成工作计划').click()
  assert response.value.ok,response.value.text();page.get_by_text('工作计划已生成。初始货位将在创建运行时优化。').wait_for();return response.value.json()['workload']
 first=generate();assert len(first['initial'])==4 and len(first['inbound'])==3
 assert [i['arrival_time'] for i in first['inbound']]==[0,11,22]
 assert all(i['inbound_port']=='in2' for i in first['inbound']);assert all(o['outbound_port']=='out1' for o in first['outbound'])
 assert [o['release_time'] for o in first['outbound'][-3:]]==[7,18,29];assert generate()==first
 with page.expect_download() as result:page.get_by_role('link',name='下载生成的计划').click()
 assert zipfile.is_zipfile(result.value.path())
 page.get_by_label('初始库存设置').select_option('count');page.get_by_label('初始货物').fill('1');second=generate();assert len(second['initial'])==1
 params.fill('{"inbound_count":2}');page.get_by_role('button',name='生成工作计划').click();page.get_by_text('数量、库存率和随机种子请使用界面控件设置。').wait_for()
 assert not errors,errors;print('generator: rate/count, seeded repeatability, timing, port weights and real Excel downloads passed; errors',errors);browser.close()
