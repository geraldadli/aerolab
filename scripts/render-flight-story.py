"""Build the standalone visual reading edition. Requires the Python markdown package.

Screenshots are embedded so the HTML can be shared as one file. The editable
Markdown and original screenshots remain alongside the technical documentation.
"""
from pathlib import Path
import base64
import re
import markdown

docs = Path(__file__).resolve().parents[1] / 'docs'
source = (docs/'aircraft-flight-story.md').read_text(encoding='utf-8')
body = markdown.markdown(source, extensions=['tables', 'toc'])
body = re.sub(r'<p><img alt="([^"]*)" src="assets/([^"]+)" /></p>\s*<p><em>(.*?)</em></p>',
              r'<figure><img alt="\1" src="assets/\2"><figcaption>\3</figcaption></figure>', body, flags=re.S)
def embedded(match):
    path=docs/match.group(1)
    return 'src="data:image/jpeg;base64,'+base64.b64encode(path.read_bytes()).decode()+'"'
body=re.sub(r'src="(assets/[^"]+)"',embedded,body)
body=body.replace('<h2 id="a-visual-development-story">A visual development story</h2>',
                  '<p class="subtitle">A visual development story</p>')
links=re.findall(r'<h2 id="([^"]+)">([0-9]{2}) ([^<]+)</h2>',body)
nav=''.join(f'<a href="#{ident}"><b>{n}</b> {title}</a>' for ident,n,title in links)
css='''
:root{--ink:#173f38;--muted:#58746b;--green:#236c52;--paper:#fffefa;--line:#d8e1d5;--bg:#f2f3eb}
*{box-sizing:border-box}html{scroll-behavior:auto}body{margin:0;color:var(--ink);background:var(--bg);font:17px/1.85 system-ui,-apple-system,"Segoe UI",sans-serif}a{color:#226d56;text-underline-offset:4px}a:focus-visible,button:focus-visible{outline:3px solid #bc7925;outline-offset:4px}.mast{background:#123e35;color:#ecf5e8;padding:16px max(24px,calc((100vw - 1120px)/2));display:flex;align-items:center;justify-content:space-between;gap:24px;font-size:12px;letter-spacing:.08em}.mast strong{font-size:19px;letter-spacing:-.05em}.mast a{color:inherit}article{max-width:1120px;margin:0 auto;padding:58px 24px 70px}h1{font-family:Georgia,serif;font-weight:400;font-size:clamp(40px,6vw,72px);letter-spacing:-.035em;line-height:1.09;margin:12px 0 20px;max-width:1000px}p.subtitle{color:#687c62;font:600 12px system-ui;letter-spacing:.15em;text-transform:uppercase;margin:0 0 28px}p,ul,blockquote{max-width:780px}p{margin:18px 0}h2{font-family:Georgia,serif;font-size:clamp(27px,3vw,37px);font-weight:400;line-height:1.3;margin:72px 0 24px;padding-top:25px;border-top:1px solid var(--line);scroll-margin-top:24px}strong{font-weight:650}figure{margin:32px 0 28px;border:1px solid #d2decf;border-radius:12px;background:white;overflow:hidden;box-shadow:0 14px 36px #2141320b}figure img{display:block;width:100%;height:auto;max-height:820px;object-fit:contain;background:#f7f9f3;cursor:zoom-in}figcaption{padding:18px 23px;font:14px/1.65 system-ui;color:var(--muted);border-top:1px solid var(--line);background:#fafbf6}blockquote{margin:28px 0;padding:6px 24px;border-left:4px solid #be863f;background:#f5ebd9;border-radius:0 8px 8px 0;color:#684c25}blockquote p{margin:12px 0}table{border-collapse:collapse;width:100%;font-size:15px;line-height:1.65;margin:28px 0;background:var(--paper)}th,td{padding:15px 18px;text-align:left;border-bottom:1px solid var(--line);vertical-align:top}th{font-size:12px;text-transform:uppercase;letter-spacing:.04em;color:#436551;background:#e6eddf}tbody tr:last-child td{border-bottom:2px solid #9cb79f}code{font-size:.85em;background:#e7ece2;padding:2px 5px;border-radius:4px}ul{padding-left:23px}li{margin:10px 0}nav.contents{max-width:1120px;margin:0 auto;padding:0 24px 28px;display:flex;flex-wrap:wrap;gap:8px}nav.contents a{background:#e7ece0;border-radius:6px;padding:6px 11px;font-size:11px;text-decoration:none;color:#486254}nav.contents b{color:#226849;margin-right:4px}.contents-label{max-width:1120px;margin:0 auto;padding:20px 24px 8px;font-size:11px;letter-spacing:.12em;text-transform:uppercase;color:#5c7768}footer{padding:24px;text-align:center;font-size:12px;color:#62796c;border-top:1px solid var(--line)}dialog{padding:10px;border:0;border-radius:8px;max-width:96vw;max-height:94vh;background:#fff}dialog::backdrop{background:#0b201bd9}dialog img{max-width:92vw;max-height:84vh;object-fit:contain;display:block}dialog button{display:block;margin:0 0 8px auto;padding:5px 12px;border:1px solid #c5d3c3;border-radius:5px;background:#f2f5ef;color:#234b3e;font:14px system-ui;cursor:pointer}
@media(max-width:600px){article{padding:30px 18px}body{font-size:16px;line-height:1.8}.mast{padding:14px 18px;gap:15px}.mast span{display:none}h2{margin-top:52px}figure{margin-left:-4px;margin-right:-4px}figcaption{padding:14px;font-size:12px}th,td{padding:10px 8px;font-size:12px}nav.contents{padding:0 18px 18px}.contents-label{padding-left:18px}}
@media print{body{background:white;font-size:11pt;line-height:1.6}.mast{color:#173f38;background:white;border-bottom:1px solid #aaa}.mast a,nav.contents,.contents-label{display:none}article{padding:0;max-width:none}h1{font-size:36pt}h2{font-size:22pt;break-after:avoid;margin:32px 0 16px}figure{break-inside:avoid;box-shadow:none;margin:20px 0}figure img{max-height:175mm}blockquote,table{break-inside:avoid}a{color:inherit}footer{font-size:9pt}}
'''
css += '''
/* The reading edition shares the console palette; print remains paper-friendly. */
@media screen {
 :root{--ink:#e7eee7;--muted:#aab9b3;--paper:#10181b;--line:#34433f;--bg:#090f11}
 a{color:#c8ef67}a:focus-visible,button:focus-visible{outline-color:#c8ef67}
 .mast{background:#10181b;color:#c8ef67;border-bottom:1px solid var(--line)}
 h1,h2{font-family:system-ui,-apple-system,"Segoe UI",sans-serif;font-weight:750;letter-spacing:-.035em}
 p.subtitle,.contents-label,footer{color:var(--muted)}
 figure{border-color:var(--line);border-radius:0;background:var(--paper);box-shadow:none}
 figure img{background:var(--bg)}figcaption{background:var(--paper)}
 blockquote{background:#18251b;color:#dbe9c5;border-left-color:#c8ef67;border-radius:0}
 th{background:#1b2925;color:#c8ef67}tbody tr:last-child td{border-bottom-color:var(--line)}
 code{background:#203028;border-radius:0}
 nav.contents a{background:#10181b;color:#b9c6bf;border:1px solid var(--line);border-radius:0}
 nav.contents b{color:#c8ef67}
 dialog{background:#10181b;border:1px solid var(--line);border-radius:0}
 dialog button{background:#c8ef67;color:#10181b;border:0;border-radius:0}
}
'''
html='''<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>AeroLab visual development story</title><style>'''+css+'''</style></head><body>
<div class="mast"><strong>AeroLab / Project journal</strong><span>IDEA → MODEL → FLIGHT → ATC CONSOLE</span><a href="https://virtual-aerospace-lab-f22bb.web.app/flight.html">Open the lab ↗</a></div>
<p class="contents-label">Follow the build</p><nav class="contents" aria-label="Story chapters">'''+nav+'''</nav><article>'''+body+'''</article>
<footer>AeroLab · Development checkpoint 16 November 2026 · Click a screenshot to inspect it · Print layout included</footer>
<dialog id="image-view"><button type="button" aria-label="Close enlarged screenshot">Close ×</button><img alt=""></dialog>
<script>const viewer=document.getElementById('image-view');document.querySelectorAll('figure img').forEach(img=>{img.tabIndex=0;img.setAttribute('role','button');img.setAttribute('aria-label','Enlarge: '+img.alt);const open=()=>{viewer.querySelector('img').src=img.src;viewer.querySelector('img').alt=img.alt;viewer.showModal();};img.addEventListener('click',open);img.addEventListener('keydown',e=>{if(e.key==='Enter'||e.key===' '){e.preventDefault();open();}});});viewer.querySelector('button').addEventListener('click',()=>viewer.close());viewer.addEventListener('click',e=>{if(e.target===viewer)viewer.close();});</script></body></html>'''
(docs/'aircraft-flight-story.html').write_text(html,encoding='utf-8')
print(f'Built visual story: {len(links)} chapters; {body.count("<figure>")} screenshots; {len(html):,} characters')
