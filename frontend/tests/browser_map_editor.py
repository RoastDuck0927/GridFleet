"""Exercise real server-side map validation and editor interactions."""
import json,os
from playwright.sync_api import sync_playwright
base=os.environ['GRIDFLEET_BASE_URL']
warehouse={'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},{'id':'in2','row':4,'col':0,'type':'INBOUND'},{'id':'out1','row':0,'col':6,'type':'OUTBOUND'},{'id':'out2','row':4,'col':6,'type':'OUTBOUND'},{'id':'ch','row':4,'col':3,'type':'CHARGING'}]}
with sync_playwright() as p:
 browser=p.chromium.launch(headless=True,args=['--enable-webgl','--ignore-gpu-blocklist']);page=browser.new_page(viewport={'width':1440,'height':960});errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
 page.goto(base,wait_until='networkidle')
 if page.locator('.history-item').count():
  page.locator('.history-item').first.click();page.get_by_role('link',name='XLSX').wait_for()
 page.locator('input[type=file]').nth(0).set_input_files({'name':'map.json','mimeType':'application/json','buffer':json.dumps(warehouse).encode()});page.get_by_text('地图已校验。').wait_for()
 assert '尚无运行' in page.locator('footer').inner_text() and page.locator('.summary-strip strong').nth(2).inner_text()=='—'
 page.get_by_role('button',name='编辑地图').click();dialog=page.get_by_role('dialog');grid=dialog.get_by_label('地图编辑网格')
 def point(row,col):return grid.evaluate('''(el, pos) => {let p=el.createSVGPoint();p.x=pos[1]+.5;p.y=pos[0]+.5;let q=p.matrixTransform(el.getScreenCTM());return {x:q.x,y:q.y}}''',[row,col])
 def drag(a,b):
  x=point(*a);y=point(*b);page.mouse.move(x['x'],x['y']);page.mouse.down();page.mouse.move(y['x'],y['y'],steps=4);page.mouse.up()
 dialog.get_by_label('编辑范围').select_option('row');dialog.get_by_label('格子类型').select_option('A');drag((2,2),(2,2))
 dialog.get_by_label('编辑范围').select_option('column');dialog.get_by_label('格子类型').select_option('A');drag((2,2),(2,2))
 dialog.get_by_label('编辑范围').select_option('框选');dialog.get_by_label('格子类型').select_option('S');drag((1,1),(1,2))
 dialog.get_by_label('编辑范围').select_option('单格');dialog.get_by_label('格子类型').select_option('S');drag((3,3),(3,3))
 dialog.get_by_label('设施名称 0,0').fill('in2');dialog.get_by_role('button',name='校验地图').click();dialog.get_by_role('status').wait_for();assert 'duplicate' in dialog.get_by_role('status').inner_text().lower()
 dialog.get_by_label('设施名称 0,0').fill('in-renamed');dialog.get_by_role('button',name='校验地图').click();dialog.get_by_text('地图校验通过。').wait_for()
 with page.expect_download() as result:dialog.get_by_role('button',name='导出 JSON').click()
 path=result.value.path();export=json.loads(open(path).read());assert export['grid'][1][1:3]=='SS' and export['facilities'][0]['id']=='in-renamed';assert page.request.post(base+'/api/maps/validate',data=export).ok
 dialog.get_by_label('行数').fill('6');dialog.get_by_label('列数').fill('8');dialog.get_by_role('button',name='调整尺寸').click();assert dialog.get_by_label('地图编辑网格').get_attribute('viewBox')=='0 0 8 6'
 dialog.get_by_role('button',name='保存地图').click();page.get_by_text('已编辑地图').wait_for();assert not errors,errors
 page.get_by_role('button',name='编辑地图').click();dialog=page.get_by_role('dialog');dialog.get_by_role('button',name='新建空地图').click();dialog.get_by_role('button',name='保存地图').click();dialog.get_by_role('status').wait_for();assert dialog.get_by_role('status').is_visible();dialog.get_by_role('button',name='取消').click()
 print('editor: cell/row/column/rectangle, naming, invalid rejection, export, resize and save passed; errors',errors)
 browser.close()
