"""Dry-run adapter to the original project's local-LLM parser. Publishes no ROS topics."""
import argparse,json,os,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
LEGACY=Path(os.environ.get('RBY1_NATURAL_LANGUAGE_SOURCE',
    ROOT/'integrations/legacy_ros2/sm_natural_language_task')).expanduser().resolve()
if not (LEGACY/'sm_natural_language_task/natural_language_task_parser.py').is_file():
    raise FileNotFoundError('Natural-language package missing; restore integrations/legacy_ros2 or set RBY1_NATURAL_LANGUAGE_SOURCE: '+str(LEGACY))
sys.path.insert(0,str(LEGACY))
from sm_natural_language_task.natural_language_task_parser import NaturalLanguageTaskParser,DEFAULT_OLLAMA_MODEL

def parse(text,model=DEFAULT_OLLAMA_MODEL):
    # Reuse the original pure parsing methods without constructing a ROS node,
    # publisher or command execution interface.
    parser=NaturalLanguageTaskParser.__new__(NaturalLanguageTaskParser)
    parser.model=model;parser.ollama_url=os.environ.get('RBY1_OLLAMA_URL','http://127.0.0.1:11434/api/chat')
    parser.request_timeout_sec=60.;parser.max_query_length=80
    start=time.monotonic()
    if parser.contains_unresolved_reference(text):
        payload={'needs_clarification':True,'reason':'unresolved reference in command'}
    else:payload=parser.parse_with_ollama(text)
    ok,reason,pick,place=parser.validate_result(payload)
    return {'input':text,'ok':ok,'reason':reason,'action':'pick_and_place' if ok else None,'pick':pick,'place':place,'raw':payload,'model':model,'elapsed_s':round(time.monotonic()-start,3),'robot_execution':False,'parser_source':str(LEGACY/'sm_natural_language_task/natural_language_task_parser.py')}

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('text',nargs='?',default='빨간색 캔을 분홍색 박스에 넣어줘');p.add_argument('--verify',action='store_true');p.add_argument('--output',type=Path);args=p.parse_args()
    if args.verify:
        cases=[('빨간색 캔을 분홍색 박스에 넣어줘',('red can','pink box')),('분홍색 박스에 빨간색 캔을 넣어줘',('red can','pink box')),('파란색 캔을 노란색 박스에 넣어줘',('blue can','yellow box')),('사과를 분홍색 박스에 넣어줘',('apple','pink box')),('빨간색 캔을 집어줘',None),('그것을 저기에 넣어줘',None)]
        results=[]
        for text,expected in cases:
            r=parse(text);r['expected']=expected;r['passed']=((r['pick'],r['place'])==expected and r['ok']) if expected else not r['ok'];results.append(r);print(json.dumps(r,ensure_ascii=False),flush=True)
        data={'passed':all(r['passed'] for r in results),'cases':results,'scope':'Actual local LLM phrase extraction and validation only; no perception, DB lookup or robot execution.'}
    else:data=parse(args.text);print(json.dumps(data,ensure_ascii=False,indent=2))
    if args.output:args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
    if args.verify and not data['passed']:raise SystemExit(1)
if __name__=='__main__':main()
