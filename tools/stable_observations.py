"""Bounded re-acquisition of camera windows without weakening freeze criteria."""
import json

def acquire_stable_window(acquire,validate,attempts=3):
 failures=[]
 for attempt in range(1,attempts+1):
  folder=acquire(attempt)
  rows=[json.loads(line) for line in (folder/'history.jsonl').read_text().splitlines()]
  try:validate(rows)
  except ValueError as exc:
   failures.append(dict(attempt=attempt,error=str(exc)))
   continue
  return folder,failures
 raise ValueError('No stable camera window after bounded re-acquisition: '+str(failures))
