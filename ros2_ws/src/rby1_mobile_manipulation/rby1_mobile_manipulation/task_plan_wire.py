"""Explicit conversions; never hide a task plan in an unversioned JSON string."""
FIELDS=('step_id','instruction','operation','pick_object_ids','place_object_id','source_station_id','destination_station_id')
def plan_dict(msg):
    return dict(plan_id=msg.plan_id,configuration_id=msg.configuration_id,execution_policy=msg.execution_policy,
      steps=[{k:list(getattr(s,k)) if k=='pick_object_ids' else getattr(s,k) for k in FIELDS} for s in msg.steps])
def plan_message(data):
    from rby1_interfaces.msg import TaskPlan,TaskStep
    return TaskPlan(plan_id=data['plan_id'],configuration_id=data['configuration_id'],
                    execution_policy=data['execution_policy'],steps=[TaskStep(**s) for s in data['steps']])
