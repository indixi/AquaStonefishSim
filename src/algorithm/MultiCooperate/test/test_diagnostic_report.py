"""Exercise the offline report's file loading and navigation without a browser."""
from pathlib import Path
import shutil
import subprocess
import unittest


class ReportTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which('node'), 'Node.js is needed for the offline JS test')
    def test_load_restart_sessions_select_error_and_nearest_image(self):
        html=(Path(__file__).resolve().parents[1]/'diagnostic_ui/report.html').read_text(encoding='utf-8')
        script=html.split('<script>')[1].split('</script>')[0]
        shim=r'''
const assert=require('assert');
const context=new Proxy({}, {get:(o,k)=>o[k]||(()=>{}),set:(o,k,v)=>(o[k]=v,true)});
function element(){return {value:'20',children:[],width:1500,height:900,
 getContext:()=>context,replaceChildren(...a){this.children=a;},append(x){this.children.push(x);},
 add(x){this.children.push(x);},removeAttribute(k){delete this[k];}};}
const elements={};global.document={getElementById:id=>elements[id]||(elements[id]=element()),createElement:element};
global.Option=function(text,value){return {text,value};};
'''
        check=r'''
(async()=>{
const records=[
 {kind:'config',robot:'follower_1',boot:'f1a',session:'run1',stamp:100},
 {kind:'config',robot:'leader',boot:'la',session:'run1',stamp:101},
 {kind:'rx_error',robot:'leader',stamp:102,error:'unreliable symbol window',rows:[{row:'leader / decode',start:102,end:102.05,value:'ERROR'}]},
 {kind:'image',robot:'leader',stamp:102.1,file:'frames/leader.jpg'},
 {kind:'config',robot:'follower_1',boot:'f1b',session:'run2',stamp:200},
 {kind:'config',robot:'leader',boot:'lb',session:'run2',stamp:201},
 {kind:'rx_frame',robot:'leader',stamp:202,frame_kind:'ACK'}];
$('file').files=[{text:async()=>records.map(e=>JSON.stringify(e)).join('\n')}];
await $('file').onchange();
assert.equal(sessions.length,2);assert.equal($('session').children.length,3);
$('session').value='0';$('session').onchange();
assert.equal(min,100);assert(max<200);assert.equal($('errors').children.length,1);
$('errors').children[0].onclick();assert.equal($('photo').src,'frames/leader.jpg');
assert($('details').textContent.includes('unreliable symbol window'));
inspect({kind:'tx_plan',robot:'leader',stamp:100,symbols:['BLUE']},102.1);
assert.equal($('photo').src,'frames/leader.jpg','a clicked late TX symbol must not use the frame start image');
$('session').value='1';$('session').onchange();
assert.equal(min,200);assert.equal($('errors').children.length,1);
$('errors').children[0].onclick();assert.equal($('photo').src,undefined);
assert($('status').textContent.includes('0/6'));
console.log('report loading, session grouping, error selection and image matching OK');
})().catch(e=>{console.error(e);process.exitCode=1;});
'''
        result=subprocess.run(['node'],input=shim+script+check,text=True,encoding='utf-8',capture_output=True,timeout=20)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)


if __name__=='__main__':unittest.main()
