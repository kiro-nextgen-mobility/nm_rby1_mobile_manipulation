"""Durable deduplication for language requests before control is acquired."""
import json,sqlite3
from threading import Lock
class Journal:
    def __init__(self,path):
        self.db=sqlite3.connect(path,check_same_thread=False);self.lock=Lock();self.active=None
        self.db.execute('CREATE TABLE IF NOT EXISTS tasks(id TEXT PRIMARY KEY,digest TEXT NOT NULL,result TEXT)');self.db.commit()
    def reserve(self,key,digest,enabled):
        with self.lock,self.db:
            row=self.db.execute('SELECT digest,result FROM tasks WHERE id=?',(key,)).fetchone()
            if row:return '' if row[0]==digest and row[1] is not None else 'ID is active or content differs'
            if not enabled:return 'Motion is disabled'
            unresolved=any(value is None or json.loads(value).get('error_code')=='OUTCOME_UNKNOWN' for value, in self.db.execute('SELECT result FROM tasks'))
            if self.active or unresolved:return 'A prior task is active or unresolved'
            self.db.execute('INSERT INTO tasks VALUES(?,?,NULL)',(key,digest));self.active=key;return ''
    def replay(self,key):
        with self.lock:
            row=self.db.execute('SELECT result FROM tasks WHERE id=?',(key,)).fetchone()
            return json.loads(row[0]) if row and row[0] else None
    def finish(self,key,result):
        with self.lock,self.db:
            self.db.execute('UPDATE tasks SET result=? WHERE id=?',(json.dumps(result),key));self.active=None
