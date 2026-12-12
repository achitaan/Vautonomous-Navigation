"""Optional browser integration test against a paused './sim start --cpu --map highlands'."""
import json
from playwright.sync_api import sync_playwright

with sync_playwright() as pw:
    browser=pw.chromium.launch(executable_path='/usr/bin/chromium',args=[
        '--enable-unsafe-swiftshader','--use-gl=angle','--use-angle=swiftshader'])
    page=browser.new_page(viewport={'width':1280,'height':760})
    page.set_default_timeout(35000)
    errors=[]
    page.on('pageerror', lambda error: errors.append(str(error)))
    page.goto('http://127.0.0.1:3000')
    page.wait_for_selector('text=Connected')
    page.wait_for_selector('.scene canvas')
    def click(label):
        page.get_by_text(label,exact=True).first.click()
    def wait_state(pred):
        page.wait_for_function('async () => {let s=await (await fetch("/state")).json(); return ('+pred+');}')
    click('View map')
    page.locator('button.row').filter(has_text='West Mill').click()
    wait_state('s.goal===9 && s.path.length>500')
    click('Model')
    page.wait_for_selector('text=Mint · landmarks',state='visible')
    click('Chase')
    click('Sensors')
    page.wait_for_function('Array.from(document.querySelectorAll(".sensors img")).filter(i=>i.naturalWidth>0).length===6')
    click('depth')
    click('Manual')
    wait_state('s.manual && s.paused')
    click('Start drive')
    wait_state('!s.paused')
    page.keyboard.down('w')
    wait_state('s.ego.speed>0')
    page.keyboard.up('w')
    click('Emergency stop')
    wait_state('s.emergency && s.paused && Math.abs(s.ego.speed)<.05')
    click('Autonomous')
    page.get_by_label('Restart').click()
    wait_state('!s.manual && s.paused && !s.emergency && s.frame===1')
    page.get_by_label('Single step').click()
    wait_state('s.frame===2 && s.paused')
    for w,h in [(1280,760),(390,844)]:
        page.set_viewport_size({'width':w,'height':h})
        page.screenshot(path='build/test-web-'+str(w)+'.png')
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth')
    assert not errors,errors
    browser.close()
    print('Dashboard passed rendering, 10th goal, six camera views, takeover, braking, reset and layout checks.')
