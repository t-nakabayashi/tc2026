"""最終回復の発動、頻度、経路検査、成功・再失敗と待機列の再評価。"""
import json
import math
from dataclasses import replace
from types import SimpleNamespace as NS
import pytest
from route_follower.follower_core import FollowerCore, Pose, Route, Waypoint, AdviceDecision
from route_follower.recovery_core import RecoveryScan, GroundGrid, validate_plan, scan_path_clear


class Scene:
    def __init__(self, monkeypatch, queue=False, width=2.):
        self.now=100.
        monkeypatch.setattr('route_follower.follower_core.time.time',lambda:self.now)
        self.core=FollowerCore(NS(info=lambda *_:None));self.core.use_ai_advice=True
        self.core.recovery_enabled=True
        wps=[Waypoint('goal',Pose(5,0),left_open=width,right_open=width,line_stop=queue)]
        if queue:wps.append(Waypoint('signal',Pose(7,0),signal_stop=True))
        self.core.update_route(Route(1,wps));self.core.update_pose(Pose(0,0));self.core.tick()
        self.scan=RecoveryScan((0,0,0),tuple([20.]*721),-math.pi,math.pi/360,.05,20.)
        self.ground=GroundGrid((-5,-5,0),.25,80,80,tuple([0]*6400))
        self.advance(2.2)

    def advance(self, duration, blocked=True, sensors=True, pose=None):
        end=self.now+duration
        while self.now<end-1e-8:
            self.now=min(end,self.now+.1)
            c=self.core
            if pose is not None:c.update_pose(pose)
            else:c.update_pose(c.current_pose)
            c.update_wheel_odometry(0.,0.)
            if sensors:
                c.update_hint_stat(blocked,.8,.9,True)
                c.update_recovery_scan(self.scan);c.update_ground_support(self.ground)
            c.tick()

    def require_recovery(self):
        self.core._recovery_failures=3
        self.advance(.1)
        return self.core.take_advice_request()

    def answer(self, request, points=(), index=0):
        decision=AdviceDecision(recovery_plan_json=json.dumps({'waypoints':list(points),
            'rejoin_index':index,'rationale':'tested'}))
        assert self.core.submit_advice(decision,context=request.context)
        self.advance(.1)


@pytest.mark.parametrize('changes', [
    {'angle_min': float('nan')}, {'angle_increment': float('nan')},
    {'range_max': float('inf')}, {'offset_x': float('nan')},
    {'angle_min': 1e308, 'angle_increment': 1e308},
])
def test_invalid_reference_scan_does_not_block_recovery(monkeypatch, changes):
    s = Scene(monkeypatch)
    s.scan = replace(s.scan, **changes)
    request = s.require_recovery()
    assert request.purpose == 'recovery'
    context = json.loads(request.context_json)
    assert context['scan_rays_angle_range'] == []
    assert context['scan_origin_map'] is None
    assert s.core.status.name == 'WAITING_OBSTACLE'
    s.answer(request, [{'x': 1., 'y': 1.}])
    assert s.core._recovery_active


def test_reference_scan_missing_beams_are_json_safe(monkeypatch):
    s = Scene(monkeypatch)
    s.scan = replace(s.scan, ranges=(math.nan, math.inf, -math.inf, 3.))
    request = s.require_recovery()
    context = json.loads(request.context_json)
    assert [ray[1] for ray in context['scan_rays_angle_range']] == [None, 20., None, 3.]


def test_invalid_recovery_context_waits_for_next_retry_slot(monkeypatch):
    s = Scene(monkeypatch)
    core = s.core
    build_context = core._build_recovery_context
    monkeypatch.setattr(core, '_build_recovery_context', lambda: {'invalid': math.nan})
    assert s.require_recovery() is None
    assert core.status.name == 'WAITING_OBSTACLE'
    assert not core._recovery_active and not core._advice_inflight
    assert core._recovery_request_data is None
    assert core._recovery_history[-1]['reason'] == 'recovery_invalid_context'
    monkeypatch.setattr(core, '_build_recovery_context', build_context)
    s.advance(.1)
    assert core.take_advice_request() is None
    s.advance(core._recovery_next_call - 30. - s.now + .1)
    assert core.take_advice_request().purpose == 'recovery'


def test_three_actual_failures_escalate_but_two_do_not(monkeypatch):
    s=Scene(monkeypatch);c=s.core
    for failure in range(3):
        c._start_avoidance_sequence(c.route.waypoints[0],c.current_pose,.8,.9)
        c._retry_obstacle('avoidance_failed')
        s.advance(.1)
        assert c._recovery_failures==failure+1
        assert c._recovery_required == (failure==2)
    r=c.take_advice_request();assert r.purpose=='recovery'
    assert len(json.loads(r.context_json)['failed_attempts'])==3


def test_no_space_sixty_seconds_and_no_earlier(monkeypatch):
    s=Scene(monkeypatch,width=0);c=s.core
    c._keep_waiting_without_room();s.advance(59.8)
    assert not c._recovery_required
    s.advance(.3);assert c._recovery_required
    assert c.take_advice_request().purpose=='recovery'


def test_failure_and_timeout_are_rate_limited_without_total_limit(monkeypatch):
    s=Scene(monkeypatch);r=s.require_recovery();c=s.core
    request_times=[]
    for i in range(5):
        assert r and r.purpose=='recovery'
        request_times.append(s.now)
        next_slot=c._recovery_next_call
        c.submit_advice(None,'server_unavailable',r.context);s.advance(.1)
        s.advance(next_slot-30.-s.now-.1)
        assert c.take_advice_request() is None
        s.advance(.2)
        r=c.take_advice_request()
        assert c.take_advice_request() is None
    assert c._recovery_required
    assert request_times[1]-request_times[0] >= 30.
    assert all(b-a >= 59.9 for a,b in zip(request_times[1:],request_times[2:]))


def test_request_timeout_invalidates_late_result(monkeypatch):
    s=Scene(monkeypatch);r=s.require_recovery();s.advance(30.1)
    assert s.core.advice_request_context is None
    assert not s.core.submit_advice(AdviceDecision(),context=r.context)
    next_request=s.core.take_advice_request()
    assert next_request and next_request.context != r.context
    assert not s.core._recovery_active


def test_plan_execution_rejoins_existing_stop_without_releasing_it(monkeypatch):
    s=Scene(monkeypatch);c=s.core;c.route.waypoints[0].line_stop=True
    r=s.require_recovery();s.answer(r,[{'x':1,'y':1},{'x':3,'y':1}])
    assert c._recovery_active and len(c.avoid_subgoals)==3
    for point in (Pose(1,1),Pose(3,1),Pose(5,0)):
        s.advance(.1,pose=point)
    assert not c._recovery_active
    assert c.status.name in ('ALIGNING_STOP','WAITING_STOP')
    assert c.index==0


def test_stagnant_rescue_retains_history_and_retries_after_cooldown(monkeypatch):
    s=Scene(monkeypatch);c=s.core;r=s.require_recovery();s.answer(r,[{'x':1,'y':1}])
    assert c._recovery_active
    s.advance(30.2)
    assert not c._recovery_active and c._recovery_required
    assert c._recovery_history[-1]['kind']=='recovery'
    assert c.take_advice_request().purpose=='recovery'
    assert not c._recovery_active


@pytest.mark.parametrize('change', ['route','front_clear'])
def test_obsolete_reply_cannot_restart_recovery(monkeypatch,change):
    s=Scene(monkeypatch);r=s.require_recovery();c=s.core
    if change=='route':c.update_route(Route(2,[Waypoint('new',Pose(8,0))],require_manual_start=True))
    s.advance(.1,blocked=change!='front_clear')
    assert not c.submit_advice(AdviceDecision(),context=r.context)
    assert not c._recovery_required


def test_front_clear_has_priority_over_valid_reply_in_same_tick(monkeypatch):
    s=Scene(monkeypatch);c=s.core;r=s.require_recovery()
    decision=AdviceDecision(recovery_plan_json=json.dumps({
        'waypoints':[{'x':1,'y':1}], 'rejoin_index':0}))
    assert c.submit_advice(decision,context=r.context)
    s.advance(.1,blocked=False)
    assert not c._recovery_active and not c._recovery_required
    assert not c.avoid_active and not c.avoid_subgoals
    assert c.status.name=='RUNNING'


def prefetch_scene(monkeypatch, wait=60.):
    s=Scene(monkeypatch);c=s.core
    if wait==10.:
        c.gpt_test_mode=True
        assert c._start_avoidance_sequence(c.route.waypoints[0],c.current_pose,.8,.9)
        c._retry_obstacle('avoidance_failed')
        deadline=s.now+10.
        s.advance(.1)
    else:
        deadline=s.now+60.
        c._recovery_next_call=deadline
        c._recovery_failures=3
        s.advance(29.9)
        assert c.take_advice_request() is None
        s.advance(.2)
    r=c.take_advice_request()
    assert r and r.purpose=='recovery'
    s.answer(r,[{'x':1,'y':1}])
    assert c._recovery_pending_plan is not None and not c._recovery_active
    assert c._recovery_execute_not_before==pytest.approx(deadline)
    return s,deadline


@pytest.mark.parametrize('wait',[10.,60.])
def test_prefetched_plan_waits_until_execution_deadline_without_more_calls(monkeypatch,wait):
    s,deadline=prefetch_scene(monkeypatch,wait);c=s.core
    sequence=c.avoid_plan_sequence
    display=c._obstacle_display_state()
    assert display['obstacle_phase']=='recovery_plan_ready'
    assert display['obstacle_wait_remaining_sec']==pytest.approx(deadline-s.now)
    s.advance(deadline-s.now-.01)
    assert c.take_advice_request() is None
    assert not c._recovery_active and c.avoid_plan_sequence==sequence
    assert c.status.name=='WAITING_OBSTACLE'
    s.advance(.02)
    assert c._recovery_active and c.avoid_plan_sequence==sequence+1
    assert c._recovery_pending_plan is None


@pytest.mark.parametrize('change',['front_clear','route','position','heading'])
def test_prefetched_plan_is_discarded_when_context_changes(monkeypatch,change):
    s,deadline=prefetch_scene(monkeypatch);c=s.core
    if change=='route':
        c.update_route(Route(2,[Waypoint('new',Pose(8,0))],require_manual_start=True))
    pose=Pose(.21,0) if change=='position' else Pose(0,0,.21) if change=='heading' else None
    s.advance(.1,blocked=change!='front_clear',pose=pose)
    assert c._recovery_pending_plan is None and not c._recovery_active
    s.advance(deadline-s.now+.1,blocked=change!='front_clear')
    assert not c._recovery_active and not c.avoid_active
    if change=='front_clear':
        assert not c._recovery_required and c.status.name=='RUNNING'


@pytest.mark.parametrize('missing',['hint','pose','stop'])
def test_due_prefetch_requires_current_inputs_and_confirmed_stop(monkeypatch,missing):
    s,deadline=prefetch_scene(monkeypatch);c=s.core
    s.advance(deadline-s.now-.1)
    s.now=deadline+.1
    c.update_hint_stat(True,.8,.9,True)
    if missing!='pose':c.update_pose(c.current_pose)
    c.update_wheel_odometry(0.,0.)
    if missing=='hint':c._hint_received_time=s.now-10.
    if missing=='pose':c._pose_received_time=s.now-10.
    if missing=='stop':c.update_wheel_odometry(.2,0.)
    c.tick()
    assert c._recovery_pending_plan is not None and not c._recovery_active
    assert c.take_advice_request() is None
    s.advance(2.3)
    assert c._recovery_active


@pytest.mark.parametrize('points,index,reason',[
    ([{'x':1,'y':1}]*4,0,'schema'),([{'x':float('nan'),'y':0}],0,'coordinates'),
    ([{'x':1,'y':1}],1,'rejoin'),([{'x':16,'y':1}],0,'range'),
    ([{'x':6,'y':1}],0,'stop_boundary')])
def test_invalid_plans_do_not_publish_motion(monkeypatch,points,index,reason):
    s=Scene(monkeypatch);c=s.core;c.route.waypoints[0].line_stop=True
    r=s.require_recovery();s.answer(r,points,index)
    assert not c._recovery_active
    assert c.status.name=='WAITING_OBSTACLE'
    assert any(reason in item['reason'] for item in c._recovery_history)


def test_outside_nominal_width_can_be_proposed(monkeypatch):
    s=Scene(monkeypatch,width=.4);c=s.core
    cells=list(s.ground.cells)
    for row in range(18,23):
        for col in range(26,30):cells[row*80+col]=100
    s.ground=GroundGrid(s.ground.origin,.25,80,80,tuple(cells))
    r=s.require_recovery()
    # 通常幅外を含む案も候補にできる。
    s.answer(r,[{'x':1,'y':1.2},{'x':3,'y':1.2}]);assert c._recovery_active


def test_unobserved_ground_does_not_reject_a_proposal(monkeypatch):
    s=Scene(monkeypatch);r=s.require_recovery()
    cells=list(s.ground.cells);cells[20*80+30]=-1
    s.ground=GroundGrid(s.ground.origin,.25,80,80,tuple(cells))
    s.advance(.1);s.answer(r)
    assert s.core._recovery_active


def test_no_current_measurements_means_no_paid_recovery_request(monkeypatch):
    s=Scene(monkeypatch);s.core._recovery_failures=3;s.advance(2.,sensors=False)
    assert s.core._recovery_required and s.core.take_advice_request() is None


def test_ray_shadow_and_out_of_fov_are_not_free_space():
    scan=RecoveryScan((0,0,0),tuple([1.]*181),-math.pi/2,math.pi/180,.05,10.)
    assert not scan_path_clear([(0,0),(3,0)],scan,.55)
    assert not scan_path_clear([(0,0),(-1,0)],scan,.55)


@pytest.mark.parametrize('field', ['angle_min','range_min','offset_x'])
def test_nonfinite_scan_metadata_is_rejected(field):
    from dataclasses import replace
    scan=RecoveryScan((0,0,0),tuple([20.]*721),-math.pi,math.pi/360,.05,20.)
    assert not scan_path_clear([(0,0),(1,0)],replace(scan,**{field:math.nan}),.55)


def test_ground_inflation_keeps_vehicle_away_from_rut():
    cells=[0]*400
    for row in range(20):cells[row*20+10]=100
    grid=GroundGrid((0,0,0),.1,20,20,tuple(cells)).inflated(.2)
    assert grid.supports((.5,1.))
    assert not grid.supports((.85,1.))
    assert not grid.supports((1.05,1.))


def test_sensor_freshness_uses_observation_time(monkeypatch):
    s=Scene(monkeypatch);c=s.core
    c.update_ground_support(s.ground,observed_age=.45)
    c.update_recovery_scan(s.scan,observed_age=.95)
    assert c._fresh_ground() and c._fresh_recovery_scan()
    s.now+=.1
    assert c._fresh_ground() is None and c._fresh_recovery_scan() is None


def test_rejoin_a_later_stop_uses_its_stop_condition_immediately(monkeypatch):
    s=Scene(monkeypatch);c=s.core
    c.route.waypoints.append(Waypoint('stop',Pose(8,0),left_open=2.,right_open=2.,line_stop=True))
    r=s.require_recovery();s.answer(r,[{'x':3.,'y':1.}],index=1)
    assert c._recovery_active
    s.advance(.1,pose=Pose(3,1));s.advance(.1,pose=Pose(8,0))
    assert c.index==1 and c.status.name in ('ALIGNING_STOP','WAITING_STOP')


@pytest.mark.parametrize('terrain',['absent','rut','blocked_scan'])
def test_recovery_starts_and_continues_without_terrain_precheck(monkeypatch,terrain):
    s=Scene(monkeypatch);c=s.core
    if terrain=='absent':
        s.scan=None;s.ground=None
    elif terrain=='rut':s.ground=GroundGrid((-5,-5,0),.25,80,80,tuple([100]*6400))
    else:s.scan=RecoveryScan((0,0,0),tuple([.2]*721),-math.pi,math.pi/360,.05,20.)
    r=s.require_recovery();assert r.purpose=='recovery'
    assert json.loads(r.context_json)['terrain_precheck'] is False
    s.answer(r,[{'x':1.,'y':3.}])
    s.advance(3.)
    assert c._recovery_active and not c._recovery_returning


def return_scene(monkeypatch):
    s=Scene(monkeypatch);c=s.core
    # 往路(5,0)->(10,0)、折返し(10,.2)、近接した復路(5,.2)。
    c.route.waypoints.extend([Waypoint('out2',Pose(10,0)),Waypoint('turn',Pose(10,.2)),
                             Waypoint('goal',Pose(5,.2,math.pi))])
    r=s.require_recovery();s.answer(r,[{'x':2.,'y':2.},{'x':8.,'y':2.}],index=1)
    assert c._recovery_active
    return s


def test_obstacle_stop_returns_to_nearby_outbound_wp_even_when_facing_return_leg(monkeypatch):
    s=return_scene(monkeypatch);c=s.core
    s.advance(2.1,pose=Pose(5,.18,math.pi))
    c._recovery_local_attempted=True  # 通常回避を使い切った後の復帰分岐。
    c.update_navigation_status('obstacle_stop');s.advance(.1)
    assert c._recovery_returning and c._recovery_rejoin==0
    assert len(c.avoid_subgoals)==1 and c.last_target==c.route.waypoints[0].pose
    assert c._obstacle_display_state()['obstacle_phase']=='recovery_returning'
    s.advance(.1)
    assert not c._recovery_active and c.index==1


def test_return_blocked_retries_gpt_with_original_cooldown(monkeypatch):
    s=return_scene(monkeypatch);c=s.core
    s.advance(2.1,pose=Pose(6,2,math.pi))
    c._recovery_local_attempted=True  # 通常回避を使い切った後の復帰分岐。
    c.update_navigation_status('obstacle_stop');s.advance(.1)
    assert c._recovery_returning and c._recovery_rejoin==0
    s.advance(2.1);c.update_navigation_status('obstacle_stop');s.advance(.1)
    assert not c._recovery_active and c._recovery_required
    assert c.take_advice_request() is None
    s.advance(c._recovery_next_call-s.now+.1)
    assert c.take_advice_request().purpose=='recovery'


@pytest.mark.parametrize('state,age',[('tracking',0.),('target_reached',0.),('input_stale',0.),('obstacle_stop',1.)])
def test_only_fresh_obstacle_stop_switches_to_route_return(monkeypatch,state,age):
    s=return_scene(monkeypatch);c=s.core
    s.advance(2.1,pose=Pose(6,2))
    c.update_navigation_status(state,observed_age=age);s.advance(.1)
    assert c._recovery_active and not c._recovery_returning


def test_obstacle_report_from_before_new_target_cannot_cancel_it(monkeypatch):
    s=Scene(monkeypatch);c=s.core;c.update_navigation_status('obstacle_stop')
    r=s.require_recovery();s.answer(r,[{'x':2,'y':2}])
    assert c._recovery_active and not c._recovery_returning


def test_route_replacement_discards_return_target(monkeypatch):
    s=return_scene(monkeypatch);c=s.core
    c._recovery_local_attempted=True
    s.advance(2.1,pose=Pose(6,2));c.update_navigation_status('obstacle_stop');s.advance(.1)
    assert c._recovery_returning
    c.update_route(Route(99,[Waypoint('new',Pose(0,0))],require_manual_start=True));s.advance(.1)
    assert not c._recovery_active and not c._recovery_returning and c.status.name=='IDLE'



def test_nearest_return_does_not_release_stop(monkeypatch):
    s=Scene(monkeypatch);c=s.core;c.route.waypoints[0].line_stop=True
    r=s.require_recovery();s.answer(r,[{'x':2,'y':2}])
    c._recovery_local_attempted=True
    s.advance(2.1,pose=Pose(4,1));c.update_navigation_status('obstacle_stop');s.advance(.1)
    assert c._recovery_returning and c._recovery_rejoin==0
    s.advance(.1,pose=Pose(5,0))
    assert not c._recovery_active and c.index==0 and c.status.name in ('WAITING_STOP','ALIGNING_STOP')


@pytest.mark.parametrize('route_arrival', [.1, .6, 1.])
def test_recovery_free_point_is_not_cut_short_by_route_arrival_radius(monkeypatch, route_arrival):
    s=Scene(monkeypatch);c=s.core
    c.arrival_threshold=route_arrival
    r=s.require_recovery();s.answer(r,[{'x':1.,'y':1.},{'x':3.,'y':1.}])
    s.advance(.1,pose=Pose(.7,1.))
    assert len(c.avoid_subgoals)==3
    assert c.last_target.x==1. and c.last_target.y==1.
    s.advance(.1,pose=Pose(.8,1.))
    assert len(c.avoid_subgoals)==2
    assert c.last_target.x==3.


def test_recovery_final_route_point_keeps_normal_arrival_radius(monkeypatch):
    s=Scene(monkeypatch);c=s.core;c.route.waypoints[0].line_stop=True
    r=s.require_recovery();s.answer(r,[{'x':1.,'y':1.}])
    s.advance(.1,pose=Pose(1.,1.));s.advance(.1,pose=Pose(4.5,0.))
    assert not c._recovery_active
    assert c.status.name in ('WAITING_STOP','ALIGNING_STOP')


def start_recovery_local_wait(monkeypatch):
    s=return_scene(monkeypatch);c=s.core
    s.advance(2.1,pose=Pose(1,0))
    c.update_navigation_status('obstacle_stop');s.advance(.1)
    assert c.status.name=='WAITING_OBSTACLE' and c._recovery_active
    assert not c._recovery_returning and not c._recovery_local_attempted
    return s


def test_gpt_route_gets_one_local_attempt_after_ten_seconds_without_gpt(monkeypatch):
    s=start_recovery_local_wait(monkeypatch);c=s.core
    remaining=list(c.avoid_subgoals);original=list(c._recovery_plan);deadline=c._recovery_next_call
    view=c._obstacle_display_state()
    assert view['obstacle_phase']=='recovery_local_wait'
    assert view['obstacle_wait_remaining_sec']==pytest.approx(10.)
    s.advance(9.9)
    assert list(c.avoid_subgoals)==remaining and c.status.name=='WAITING_OBSTACLE'
    assert c.take_advice_request() is None
    s.advance(.2)
    assert c._recovery_local_attempted and c.status.name=='AVOIDING'
    assert c._obstacle_display_state()['obstacle_phase']=='recovery_local_avoiding'
    assert 0<c.avoid_selected_offset_m<=.5
    assert list(c.avoid_subgoals)[2:]==remaining
    assert c._recovery_plan==original and c._recovery_next_call==deadline
    assert not c._recovery_history and c.take_advice_request() is None


def test_local_success_resumes_gpt_points_without_second_local_attempt(monkeypatch):
    s=start_recovery_local_wait(monkeypatch);c=s.core;remaining=list(c.avoid_subgoals)
    s.advance(10.1)
    for _,point in list(c.avoid_subgoals)[:2]:s.advance(.1,pose=point)
    assert list(c.avoid_subgoals)==remaining
    assert c._obstacle_display_state()['obstacle_phase']=='recovery_executing'
    assert c.last_target==remaining[0][1] and c._recovery_local_attempted
    sequence=c.avoid_plan_sequence
    s.advance(2.1);c.update_navigation_status('obstacle_stop');s.advance(.1)
    assert c._recovery_returning and c.avoid_plan_sequence==sequence+1
    assert c._recovery_local_wait_since is None


def test_local_failure_discards_gpt_plan_and_return_failure_retries_gpt(monkeypatch):
    s=start_recovery_local_wait(monkeypatch);c=s.core;original=list(c._recovery_plan)
    s.advance(10.1);s.advance(2.1)
    c.update_navigation_status('obstacle_stop');s.advance(.1)
    assert c._recovery_returning and len(c.avoid_subgoals)==1
    assert c._recovery_rejoin==0
    assert c._recovery_history[-1]['points_map']==original
    assert c._recovery_history[-1]['reason']=='recovery_local_failed'
    s.advance(2.1);c.update_navigation_status('obstacle_stop');s.advance(.1)
    assert not c._recovery_active and c._recovery_required
    assert c.take_advice_request() is None
    s.advance(c._recovery_next_call-s.now+.1)
    assert c.take_advice_request().purpose=='recovery'


def test_no_local_candidate_returns_without_repeated_local_planning(monkeypatch):
    s=start_recovery_local_wait(monkeypatch);c=s.core;c.avoid_max_offset_m=0.
    c.avoid_min_offset_m=0.
    s.advance(10.1)
    assert c._recovery_returning
    assert c._recovery_history[-1]['reason']=='recovery_local_no_space'
    assert c.take_advice_request() is None


def test_local_no_progress_returns_to_existing_route(monkeypatch):
    s=start_recovery_local_wait(monkeypatch);c=s.core;s.advance(10.1)
    s.advance(30.1)
    assert c._recovery_returning
    assert c._recovery_history[-1]['reason']=='recovery_local_no_progress'


def test_front_clearance_cancels_local_wait_without_using_attempt(monkeypatch):
    s=start_recovery_local_wait(monkeypatch);c=s.core;remaining=list(c.avoid_subgoals)
    s.advance(.1,blocked=False)
    assert list(c.avoid_subgoals)==remaining
    assert not c._recovery_local_attempted and c._recovery_local_wait_since is None
    assert c.status.name=='AVOIDING'


def test_stale_measurements_do_not_start_local_motion(monkeypatch):
    s=start_recovery_local_wait(monkeypatch);c=s.core
    s.advance(10.1,sensors=False)
    assert c.status.name=='WAITING_OBSTACLE' and not c._recovery_local_attempted
    s.advance(20.1,sensors=False)
    assert not c._recovery_active and c._recovery_required
    assert c._recovery_history[-1]['reason']=='recovery_local_sensor_timeout'


def test_route_change_cancels_local_wait(monkeypatch):
    s=start_recovery_local_wait(monkeypatch);c=s.core
    c.update_route(Route(99,[Waypoint('new',Pose(0,0))],require_manual_start=True));s.advance(.1)
    assert c._recovery_local_wait_since is None and not c._recovery_active
    assert c.status.name=='IDLE'


def test_recovery_candidates_never_exceed_five_forward_indices(monkeypatch):
    s=Scene(monkeypatch);c=s.core
    c.route.waypoints=[Waypoint(str(i),Pose(i+1,0)) for i in range(15)]
    c.index=3;c.avoid_rejoin_max_waypoints=12;c.recovery_max_distance_m=50.
    context=c._build_recovery_context()
    assert [p['index'] for p in context['rejoin_candidates']]==list(range(3,9))


def test_local_avoidance_preserves_unreleased_stop_boundary(monkeypatch):
    s=Scene(monkeypatch);c=s.core;c.route.waypoints[0].line_stop=True
    r=s.require_recovery();s.answer(r,[{'x':2,'y':2}])
    s.advance(2.1,pose=Pose(4,1));c.update_navigation_status('obstacle_stop');s.advance(.1)
    s.advance(10.1)
    assert not c._recovery_returning and c._recovery_active
    assert c.avoid_subgoals[0][0].startswith('recovery_local_')
    local_goals=[pose for label,pose in c.avoid_subgoals if label.startswith('recovery_local_')]
    assert len(local_goals)==2 and all(pose.x <= 4.9+1e-9 for pose in local_goals)
    c._retry_obstacle('avoidance_failed')
    s.advance(.1,pose=Pose(5,0))
    assert c.status.name in ('WAITING_STOP','ALIGNING_STOP') and c.index==0


def test_gpt_test_mode_escalates_after_one_local_failure_only(monkeypatch):
    s=Scene(monkeypatch);c=s.core
    c.status=type(c.status).IDLE
    assert c.set_gpt_test_mode(True)[0]
    c.status=type(c.status).RUNNING
    s.advance(.1)
    assert not c._recovery_required
    assert c._start_avoidance_sequence(c.route.waypoints[0],c.current_pose,.8,.9)
    c._retry_obstacle('avoidance_failed');s.advance(.1)
    assert c._recovery_failures==1 and c._recovery_required
    r=c.take_advice_request();assert r and r.purpose=='recovery'
    c.submit_advice(None,'timeout',r.context);s.advance(.1)
    s.advance(c._recovery_execute_not_before-30.-s.now-.1)
    assert c.take_advice_request() is None
    s.advance(.2);assert c.take_advice_request().purpose=='recovery'


@pytest.mark.parametrize('state',['RUNNING','AVOIDING','WAITING_OBSTACLE','STAGNATION_DETECTED','ALIGNING_STOP','ERROR'])
def test_gpt_test_mode_cannot_change_during_motion_or_recovery(monkeypatch,state):
    s=Scene(monkeypatch);c=s.core;c.status=getattr(type(c.status),state)
    assert not c.set_gpt_test_mode(True)[0]
    assert not c.gpt_test_mode


@pytest.mark.parametrize('state',['IDLE','WAITING_STOP','FINISHED'])
def test_gpt_test_mode_switch_is_not_a_start_command(monkeypatch,state):
    s=Scene(monkeypatch);c=s.core;c.status=getattr(type(c.status),state)
    before=c._get_control_snapshot();index=c.index
    assert c.set_gpt_test_mode(True)[0] and c.gpt_test_mode
    assert c.status.name==state and c.index==index and c._get_control_snapshot()==before
    assert c._make_state_dict()['gpt_test_mode']
    assert c.set_gpt_test_mode(False)[0] and not c.gpt_test_mode
    assert c.recovery_failure_threshold==3


def test_gpt_test_mode_is_runtime_only_and_requires_ai(monkeypatch):
    s=Scene(monkeypatch);c=s.core;c.status=type(c.status).IDLE
    c.use_ai_advice=False
    assert not c.set_gpt_test_mode(True)[0]
    c.use_ai_advice=True;assert c.set_gpt_test_mode(True)[0]
    c._reset_recovery();assert c.gpt_test_mode
    replacement=FollowerCore(NS(info=lambda *_:None));assert not replacement.gpt_test_mode
