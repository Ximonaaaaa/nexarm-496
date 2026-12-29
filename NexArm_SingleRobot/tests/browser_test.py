"""Browser-to-firmware test. All traffic is mock-routed to the local C++ test harness."""
import json, os, pathlib, subprocess, tempfile, time
from urllib.parse import urlparse, parse_qs
from playwright.sync_api import sync_playwright, expect

root = pathlib.Path(__file__).resolve().parent
page_html = (root.parent / 'Nex_Arm/web_page.h').read_text().split('R"HTML(')[1].split(')HTML"')[0]

class Mock:
    def __init__(self, proc):
        self.proc = proc
        self.last = time.monotonic()
        self.commands = []
        self.status = {}
        self.disconnected = False
    def handle(self, route):
        req = route.request
        url = urlparse(req.url)
        if url.hostname != 'nexarm.test':
            return route.abort()
        if url.path == '/':
            return route.fulfill(content_type='text/html; charset=utf-8',body=page_html)
        if self.disconnected:
            return route.abort()
        if url.path not in ['/status','/cmd']:
            return route.fulfill(status=404)
        fields = parse_qs(req.post_data or url.query)
        c = fields.get('c',['STATUS'])[0]
        if c!='STATUS':
            assert req.method=='POST'
            self.commands.append(c)
        now = time.monotonic()
        dt = int((now-self.last)*1000)
        self.last = now
        line = str(dt)+' '+' '.join(fields.get(k,['0'])[0] for k in ['client','rev','stamp'])+' '+c
        self.proc.stdin.write(line+'\n')
        self.proc.stdin.flush()
        code, revision, body = self.proc.stdout.readline().strip().split(' ',2)
        if c=='STATUS':
            self.status = json.loads(body)
        route.fulfill(status=int(code),headers={'X-Revision':revision},
                      content_type='application/json' if c=='STATUS' else 'text/plain',
                      body=body.replace('|','\n'))

def test(browser, binary, touch):
    proc = subprocess.Popen([binary,'--browser'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
    mock = Mock(proc)
    page = browser.new_page(viewport={'width':390 if touch else 1360,'height':850},has_touch=touch,is_mobile=touch)
    issues = []
    page.on('pageerror',lambda error:issues.append(str(error)))
    page.route('**/*',mock.handle)
    page.on("dialog",lambda d:d.accept())
    page.goto('http://nexarm.test/')
    el = page.locator
    def idle():
        expect(el('#move')).to_be_enabled(timeout=4500)
    def sent(command):
        expect(el('#console')).to_contain_text('> '+command,timeout=2500)
    try:
        expect(el('#link')).to_have_text('Online')
        idle()
        assert not issues,issues
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth')
        if 'SCREEN_DIR' in os.environ:
            page.screenshot(path=str(pathlib.Path(os.environ['SCREEN_DIR'])/('mobile.png' if touch else 'desktop.png')),full_page=True)
        if touch:
            el('#timedMode').tap()
            el('[data-d="0,1,0"]').tap()
            sent('drive 0 30 0 300')
            idle()
            el('#holdMode').tap()
            el('[data-d="0,-1,0"]').tap()
            sent('stop')
            idle()
            assert mock.commands==['drive 0 30 0 300','hold 0 -30 0','stop'],mock.commands
            for w in [320,360,430,760,820,840]:
                page.set_viewport_size({'width':w,'height':750})
                assert page.evaluate('document.documentElement.scrollWidth<=innerWidth'),w
        else:
            el('#xSlider').press('ArrowRight')
            expect(el('#x')).to_have_value('201')
            el('#pitch').fill('-20.5')
            expect(el('#pitchSlider')).to_have_value('-20.5')
            assert not mock.commands
            el('#armTime').fill('350')
            el('#move').click()
            sent('arm 201 0 200 -20.5 0 0 350')
            idle()
            el('#read').click()
            expect(el('#pitch')).to_have_value('-20.5')
            el('#jogs button').first.click()
            sent('jog 5 0 0')
            idle()
            el('[data-c="claw 60"]').click()
            sent('claw 60')
            idle()
            el('#home').click()
            sent('home')
            idle()
            el('#go').click()
            sent('go 15 20')
            idle()
            expect(el('#reported')).to_contain_text('277 / 3 / 128')
            el('#byGoal').fill('30')
            el('#go').click()
            sent('go 15 30')
            idle()
            assert abs(mock.status['by']-30)<.3, mock.status
            el('#byGoal').fill('150')
            el('#go').click()
            sent('go 15 150')
            expect(el('#state')).to_contain_text('strafing')
            el('#stop').click()
            sent('stop')
            idle()
            assert not mock.status['goPending']
            direction=el('[data-d="0,1,0"]')
            direction.hover()
            page.mouse.down()
            page.wait_for_timeout(890)
            assert mock.status['driving'] and 'keep' in mock.commands,mock.commands
            page.mouse.up()
            page.wait_for_timeout(250)
            idle()
            assert mock.commands[-1]=='stop' and not mock.status['driving']
            direction.hover()
            page.mouse.down()
            page.wait_for_timeout(150)
            page.mouse.move(12,12)
            page.mouse.up()
            page.wait_for_timeout(300)
            idle()
            assert mock.commands[-1]=='stop'
            el('#timedMode').click()
            el('[data-d="1,0,0"]').click()
            sent('drive 30 0 0 300')
            idle()
            expect(el('#go')).to_be_disabled()
            expect(el('#lock')).to_be_visible()
            el('#refY').fill('19.7')
            el('#setBy').click()
            sent('by 19.7')
            idle()
            expect(el('#go')).to_be_enabled()
            el('#cmd').fill('left 30 200')
            el('#cmd').press('Enter')
            sent('left 30 200')
            idle()
            el('#cmd').fill('drive 0 30 0')
            el('#cmd').press('Enter')
            expect(el('#feedback')).to_contain_text('[ERR]')
            el('[data-c="where"]').click()
            expect(el('#console')).to_contain_text('[WHERE]')
            mock.disconnected=True
            expect(el('#link')).to_have_text('Offline')
            expect(el('#move')).to_be_disabled()
            mock.disconnected=False
            expect(el('#link')).to_have_text('Online')
        assert not issues,issues
        print('PASS', 'touch controls and responsive widths' if touch else 'desktop controls, replies and reconnection')
    except Exception:
        print('commands',mock.commands,'status',mock.status,'errors',issues,'message',el('#feedback').inner_text())
        raise
    finally:
        page.close()
        proc.terminate()
        proc.wait()
if __name__=='__main__':
    with tempfile.TemporaryDirectory() as tmp, sync_playwright() as pw:
        binary=pathlib.Path(tmp)/'harness'
        subprocess.run(['sh',root/'build.sh',binary],check=True)
        subprocess.run([binary],check=True)
        browser=pw.chromium.launch(executable_path=os.environ.get('CHROMIUM_PATH'))
        try:
            test(browser,binary,False)
            test(browser,binary,True)
        finally:
            browser.close()
