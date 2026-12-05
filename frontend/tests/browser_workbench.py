"""Run against an isolated, real GridFleet service; no mocked simulation data."""
import base64,json,os,time
from pathlib import Path
from playwright.sync_api import sync_playwright
base=os.environ.get('GRIDFLEET_BASE_URL')
if not base or os.environ.get('GRIDFLEET_ALLOW_TEST_RUNS')!='1':
    raise SystemExit('Set GRIDFLEET_BASE_URL to an isolated service and GRIDFLEET_ALLOW_TEST_RUNS=1')
screens=Path(os.environ.get('GRIDFLEET_SCREENSHOT_DIR','/tmp'));screens.mkdir(parents=True,exist_ok=True)
warehouse={'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},{'id':'in2','row':4,'col':0,'type':'INBOUND'},{'id':'out1','row':0,'col':6,'type':'OUTBOUND'},{'id':'out2','row':4,'col':6,'type':'OUTBOUND'},{'id':'ch','row':4,'col':3,'type':'CHARGING'}]}
with sync_playwright() as p:
    browser=p.chromium.launch(headless=True,args=['--enable-webgl','--ignore-gpu-blocklist'])
    page=browser.new_page(viewport={'width':1440,'height':960},device_scale_factor=1)
    errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
    # Ensure there is a separate real completed run for the stale-replay test.
    existing=page.request.get(base+'/api/runs').json()['runs']
    if not any(item['status']=='COMPLETED' for item in existing):
        baseline=page.request.post(base+'/api/workloads/generate',data={'map':warehouse,'options':{'seed':1,'initial_count':1,'inbound_count':1}}).json()['workload']
        created=page.request.post(base+'/api/runs',data={'map':warehouse,'workload':baseline,'config':{'robot_count':2,'seed':1}})
        assert created.ok,created.text();baseline_id=created.json()['runId']
        page.request.post(base+f'/api/runs/{baseline_id}/commands',data={'commandId':'mode','command':'headless'})
        page.request.post(base+f'/api/runs/{baseline_id}/commands',data={'commandId':'start','command':'start'})
        deadline=time.monotonic()+90
        while time.monotonic()<deadline:
            result=page.request.get(base+f'/api/runs/{baseline_id}/report')
            if result.ok:break
            time.sleep(.2)
        assert result.ok and result.json()['status']['status']=='COMPLETED'
    page.goto(base,wait_until='networkidle',timeout=30000)
    page.locator('input[type=file]').nth(0).set_input_files({'name':'small-map.json','mimeType':'application/json','buffer':json.dumps(warehouse).encode()})
    page.get_by_text('地图已校验。').wait_for(timeout=15000)
    generated=page.request.post(base+'/api/workloads/generate',data={'map':warehouse,'options':{'seed':1,'initial_count':1,'inbound_count':1}})
    assert generated.ok,generated.text()
    workbook=base64.b64decode(generated.json()['workbookBase64'])
    page.locator('input[type=file]').nth(1).set_input_files({'name':'actual-workload.xlsx','mimeType':'application/vnd.openxmlformats-officedocument.spreadsheetml.sheet','buffer':workbook})
    page.get_by_text('工作计划校验通过。').wait_for(timeout=15000)
    page.get_by_label('车辆数量').fill('2');page.get_by_label('随机种子').fill('1')
    page.get_by_label('任务分配策略').select_option('nearest')
    page.get_by_text('高级仿真参数（JSON）').click();page.get_by_label('高级仿真参数',exact=True).fill('{"max_speed":-1}')
    page.get_by_role('button',name='创建运行').click();page.get_by_role('status').filter(has_text='must be positive').wait_for(timeout=10000)
    page.get_by_label('高级仿真参数',exact=True).fill('{"max_speed":1.5}')
    page.get_by_role('button',name='创建运行').click()
    page.wait_for_function("() => ![...document.querySelectorAll('button')].find(x=>x.textContent.trim()==='开始')?.disabled",timeout=30000)
    run=page.request.get(base+'/api/live').json()['run'];run_id=run['runId'];assert run['engineStatus']=='CREATED'
    config=page.request.get(base+f'/api/runs/{run_id}/scenario').json()['config'];assert config['assignment']=='nearest' and config['max_speed']==1.5
    page.screenshot(path=str(screens/'gridfleet-workbench-created.png'),full_page=True)
    for selector,expected in (('.robot-label','车辆'),('.cargo-label','货物')):
        item=page.locator(selector).first;item.scroll_into_view_if_needed();box=item.bounding_box();assert box
        page.mouse.click(box['x']+box['width']/2,box['y']+box['height']/2)
        page.locator('.detail-content .object-type').filter(has_text=expected).wait_for(timeout=5000)
        assert page.locator('.detail-content h3').is_visible()
        if expected=='车辆':
            selected_id=page.locator('.detail-content h3').inner_text().replace('R-','')
            selected_label=page.locator('.robot-label').filter(has_text=selected_id).first
            page.get_by_label('跟踪车辆').check();page.wait_for_timeout(400)
            scene=page.locator('.scene-wrap').bounding_box();current=selected_label.bounding_box();assert scene and current
            assert abs(current['x']+current['width']/2-(scene['x']+scene['width']/2))<scene['width']*.12
            page.get_by_label('跟踪车辆').uncheck()
    page.locator('.robot-label').first.focus();page.keyboard.press('Enter');page.locator('.detail-content .object-type').filter(has_text='车辆').wait_for()
    page.locator('.cargo-label').first.focus();page.keyboard.press('Space');page.locator('.detail-content .object-type').filter(has_text='货物').wait_for()
    page.get_by_role('button',name='开始',exact=True).click()
    page.wait_for_function("() => ![...document.querySelectorAll('button')].find(x=>x.textContent.trim()==='暂停')?.disabled",timeout=15000)
    page.get_by_role('button',name='暂停',exact=True).click()
    page.wait_for_function("() => ![...document.querySelectorAll('button')].find(x=>x.textContent.trim()==='单步')?.disabled",timeout=15000)
    paused=page.request.get(base+f'/api/runs/{run_id}/snapshot').json();assert paused['engineStatus']=='PAUSED'
    page.get_by_role('button',name='单步',exact=True).click();page.wait_for_timeout(500)
    stepped=page.request.get(base+f'/api/runs/{run_id}/snapshot').json();assert stepped['time']>=paused['time']
    page.get_by_label('运行速度').select_option('headless');page.get_by_role('button',name='继续',exact=True).click()
    deadline=time.monotonic()+90
    while time.monotonic()<deadline:
        response=page.request.get(base+f'/api/runs/{run_id}/report')
        if response.ok:break
        time.sleep(.2)
    assert response.ok,response.text();report=response.json();assert report['status']['status']=='COMPLETED'
    assert report['status']['cargo']['planned_outbound']==2 and report['status']['cargo']['completed_outbound']==2
    page.get_by_role('link',name='XLSX').wait_for(timeout=20000)
    panel=page.locator('.report-panel');panel.get_by_text('运行统计').wait_for();cards=panel.locator('.report-metrics > div')
    assert cards.nth(0).locator('strong').inner_text()==f"{report['status']['cargo']['outbound_completion_rate']*100:.1f}%"
    assert cards.nth(0).locator('small').last.inner_text()=='2 / 2'
    bars=panel.get_by_label('实际出库状态分布').locator('rect');cargo_report=report['status']['cargo']
    for i,key in enumerate(('completed_outbound','failed_outbound','unfinished_outbound')):
        assert abs(float(bars.nth(i).get_attribute('width'))-100*cargo_report[key]/cargo_report['planned_outbound'])<1e-9
    panel.get_by_text('车辆资源明细').click();assert panel.locator('tbody tr').count()==len(report['robots'])
    assert panel.locator('tbody tr').first.locator('td').nth(1).inner_text()==f"{report['robots'][0]['consumed_wh']:.1f}"
    page.get_by_role('button',name='重置',exact=True).click();page.get_by_text('已保留旧运行并创建新运行。').wait_for(timeout=30000)
    newer=page.request.get(base+'/api/live').json()['run'];assert newer['runId']!=run_id and newer['engineStatus']=='CREATED'
    page.get_by_role('button',name='开始',exact=True).click()
    page.wait_for_function("() => ![...document.querySelectorAll('button')].find(x=>x.textContent.trim()==='停止')?.disabled",timeout=15000)
    page.get_by_role('button',name='停止',exact=True).click();page.get_by_role('link',name='XLSX').wait_for(timeout=20000)
    page.get_by_role('button',name=run_id[:8]).click()
    page.wait_for_function('id => document.querySelector("footer").innerText.includes(id)',arg=run_id)
    assert page.get_by_label('任务分配策略').input_value()=='nearest' and json.loads(page.get_by_label('高级仿真参数',exact=True).input_value())['max_speed']==1.5
    slider=page.get_by_role('slider',name='时间')
    panel=page.locator('.events-panel');panel.get_by_text('运行事件').wait_for();panel.locator('.event-item').first.wait_for()
    assert '#0' in panel.locator('.event-item').first.inner_text()
    panel.get_by_label('搜索全部事件').fill('\"index\": 25')
    panel.get_by_text('#25',exact=False).wait_for();assert panel.locator('.event-item').count()==1
    panel.get_by_label('搜索全部事件').fill('N-000000');page.wait_for_function("() => {const x=document.querySelector('.event-item code');return x && x.textContent.includes('N-000000')}")
    panel.locator('.event-item').first.click();page.wait_for_timeout(300);assert float(slider.input_value())>=0
    panel.get_by_label('搜索全部事件').fill('no-such-event-#-identifier');panel.get_by_text('没有匹配的事件。').wait_for();panel.get_by_label('搜索全部事件').fill('');panel.locator('.event-item').first.wait_for()
    if panel.get_by_role('button',name='加载更多').count():
        before=panel.locator('.event-item').count();panel.get_by_role('button',name='加载更多').click();page.wait_for_function('n => document.querySelectorAll(".event-item").length > n',arg=before)
    slider=page.get_by_role('slider',name='时间');slider.fill('0');page.wait_for_timeout(500)
    page.get_by_role('button',name='俯视').click();robot=page.locator('svg [role=button][aria-label^="车辆 "]').first
    svg=page.locator('svg.map-2d');svg.scroll_into_view_if_needed();before=svg.get_attribute('viewBox');box=svg.bounding_box();assert box
    page.mouse.move(box['x']+box['width']*.5,box['y']+box['height']*.5);page.mouse.wheel(0,-400);page.wait_for_timeout(150)
    zoomed=svg.get_attribute('viewBox');assert zoomed!=before,(before,zoomed)
    point=svg.evaluate('''el => {const b=el.getBoundingClientRect();for(let y=b.top+20;y<Math.min(b.bottom-60,innerHeight-60);y+=30)for(let x=b.left+20;x<b.right-60;x+=30){const hit=document.elementFromPoint(x,y);if(hit&&el.contains(hit)&&!hit.closest('[role=button]'))return {x,y}}return null}''');assert point
    page.mouse.move(point['x'],point['y']);page.mouse.down();page.mouse.move(point['x']+45,point['y']+40,steps=5);page.mouse.up();page.wait_for_timeout(150)
    assert svg.get_attribute('viewBox')!=zoomed
    robot.focus();page.keyboard.press('Enter');assert page.locator('.detail-content h3').inner_text().startswith('R-')
    page.locator('svg [role=button][aria-label^="货物 "]').first.click();assert page.locator('.detail-content h3').is_visible()
    events=page.request.get(base+f'/api/runs/{run_id}/events?limit=100').json()['events'];sample=None
    for event in events:
        candidate=page.request.get(base+f'/api/runs/{run_id}/replay',params={'time':event['time']}).json()
        if any(robot.get('trajectory',{}).get('segments') for robot in candidate['robots'].values()):sample=(event['time'],candidate);break
    assert sample;at,state=sample;slider.fill(format(at,'.2f').rstrip('0').rstrip('.') if at else '0');page.get_by_label('已提交路径').check();page.wait_for_function('() => document.querySelectorAll("svg.map-2d polyline").length > 0')
    expected={tuple(' '.join(f"{p[1]},{p[0]}" for p in [robot['trajectory']['initial']]+[segment['end'] for segment in robot['trajectory']['segments']]).split()) for robot in state['robots'].values() if robot.get('trajectory',{}).get('segments')}
    actual={tuple(element.get_attribute('points').split()) for element in page.locator('svg.map-2d polyline').all()};assert actual==expected,(actual,expected)
    page.get_by_role('button',name='三维',exact=True).click();page.wait_for_timeout(500);assert not errors,errors
    page.get_by_role('button',name='俯视').click();page.get_by_label('已提交路径').uncheck();assert page.locator('svg.map-2d polyline').count()==0
    import math
    reserved=None
    for event in events:
        at=min(report['status']['logical_seconds'],math.ceil(event['time']*100)/100)
        candidate=page.request.get(base+f'/api/runs/{run_id}/replay',params={'time':at}).json()
        if candidate['reservations']:reserved=(at,candidate);break
    assert reserved;at,state=reserved;slider.fill(format(at,'.2f').rstrip('0').rstrip('.') if at else '0');page.get_by_label('货位预留').check()
    page.wait_for_function('() => document.querySelectorAll("svg.map-2d .reservation-cell").length > 0')
    rendered={(round(float(x.get_attribute('y'))-.1),round(float(x.get_attribute('x'))-.1)) for x in page.locator('svg.map-2d .reservation-cell').all()}
    assert rendered=={tuple(x['cell']) for x in state['reservations']}
    page.get_by_role('button',name='三维',exact=True).click();page.wait_for_timeout(500);assert not errors,errors
    page.get_by_role('button',name='俯视').click();page.get_by_label('货位预留').uncheck();assert page.locator('svg.map-2d .reservation-cell').count()==0
    page.get_by_label('时空预约').check();page.get_by_label('预约时刻偏移').fill('30');page.wait_for_timeout(300)
    expected_traffic={tuple(item['cell']) for item in state['trafficReservations'] if item['start']<=at+30 and (item['end'] is None or at+30<item['end'])}
    rendered_traffic={(round(float(x.get_attribute('y'))-.19),round(float(x.get_attribute('x'))-.19)) for x in page.locator('svg.map-2d .traffic-cell').all()}
    assert rendered_traffic==expected_traffic,(rendered_traffic,expected_traffic)
    page.get_by_role('button',name='三维',exact=True).click();page.wait_for_timeout(500);assert not errors,errors
    page.get_by_role('button',name='俯视').click();page.get_by_label('时空预约').uncheck();assert page.locator('svg.map-2d .traffic-cell').count()==0
    recorded=page.request.get(base+f'/api/runs/{run_id}/heatmap').json();assert recorded['metric']=='robot_center_seconds' and recorded['cells']
    page.get_by_label('停留热力').check();page.wait_for_function('n => document.querySelectorAll("svg.map-2d .heat-cell").length === n',arg=len(recorded['cells']))
    rendered_heat={(round(float(x.get_attribute('y'))-.04),round(float(x.get_attribute('x'))-.04)) for x in page.locator('svg.map-2d .heat-cell').all()}
    assert rendered_heat=={tuple(x['cell']) for x in recorded['cells']}
    page.get_by_role('button',name='三维',exact=True).click();page.wait_for_timeout(500);assert not errors,errors
    page.get_by_role('button',name='俯视').click();page.get_by_label('停留热力').uncheck();assert page.locator('svg.map-2d .heat-cell').count()==0
    with page.expect_download() as download:page.get_by_role('link',name='XLSX').click()
    assert download.value.suggested_filename.endswith('.xlsx')
    archived=page.request.get(base+'/api/runs').json()['runs'];other=next(x for x in archived if x['run_id']!=run_id and x['status']=='COMPLETED')
    page.evaluate("""id => {const original=window.fetch;window.fetch=(...args)=>{const url=String(args[0]);const promise=original(...args);return url.includes('/api/runs/'+id+'/replay?time=0')?promise.then(r=>new Promise(resolve=>setTimeout(()=>resolve(r),1400))):promise}}""",run_id)
    slider.fill('0');page.get_by_role('button',name=other['run_id'][:8]).click();page.wait_for_timeout(1800)
    assert other['run_id'] in page.locator('footer').inner_text()
    assert page.locator('.timeline-header .mono').inner_text().strip().startswith(f"{other['duration']:.2f}")
    page.get_by_role('button',name='EN',exact=True).click();assert page.get_by_text('Simulation workbench').is_visible()
    page.set_viewport_size({'width':390,'height':844});page.screenshot(path=str(screens/'gridfleet-workbench-mobile.png'),full_page=True)
    assert not page.evaluate('document.documentElement.scrollWidth > innerWidth');assert not errors,errors
    print('real run',run_id,'outbound',report['status']['cargo']['completed_outbound'],'reset',newer['runId'],'browser errors',errors)
    browser.close()
    no_gl=p.chromium.launch(headless=True,args=['--disable-webgl'])
    page=no_gl.new_page(viewport={'width':1000,'height':800});errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
    page.goto(base,wait_until='networkidle',timeout=30000);page.get_by_text('当前浏览器不支持三维，请切换俯视图。').wait_for(timeout=10000)
    page.get_by_role('button',name='俯视').click();assert page.locator('svg.map-2d').is_visible();assert not errors,errors
    print('WebGL fallback: 2D available');no_gl.close()
