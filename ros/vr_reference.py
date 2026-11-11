"""Preserve MIT holding references; never substitute measured angles for them."""
import collections
import math

PERIOD = .02
FRESH = .15
INITIAL_ERROR_LIMIT = .12
ERROR_CHANGE_LIMIT = .02


def names(arm):
    return ['openarm_'+arm+'_joint'+str(i) for i in range(1, 8)]


def parse_controller(message, arm):
    keys = list(message.joint_names)
    if len(keys) != 7 or set(keys) != set(names(arm)):
        raise ValueError('控制器关节名称不匹配：'+arm)
    def values(primary, legacy):
        for field in (primary, legacy):
            point = getattr(message, field, None)
            data = list(getattr(point, 'positions', []))
            if data and (len(data)!=7 or not all(math.isfinite(v) for v in data)):
                raise ValueError('控制器位置字段无效：'+arm)
            if len(data) == 7 and all(math.isfinite(v) for v in data):
                velocity = list(getattr(point, 'velocities', []))
                if velocity and (len(velocity) != 7 or not all(math.isfinite(v) for v in velocity)):
                    raise ValueError('控制器速度无效：'+arm)
                return dict(zip(keys, data)), dict(zip(keys, velocity or [0.]*7))
        raise ValueError('控制器缺少参考或实际位置：'+arm)
    reference, velocity = values('reference', 'desired')
    actual, _ = values('feedback', 'actual')
    return reference, actual, velocity


class ReferenceTracker:
    def __init__(self):
        self.samples = {arm:collections.deque(maxlen=80) for arm in ('left','right')}
        self.action_states = {}
        self.targets, self.baseline, self.plans, self.sent, self.history = {}, {}, {}, {}, {}

    def observe(self, arm, message, now):
        reference, actual, velocity = parse_controller(message, arm)
        self.samples[arm].append((now, reference, actual, velocity))

    def goals(self, arm, statuses, now):
        if any(type(s) is not int or s not in range(7) for s in statuses):
            raise ValueError('控制器动作状态无效：'+arm)
        self.action_states[arm] = (now, list(statuses))

    def current(self, arm, measured, now):
        if not self.samples[arm] or not 0 <= now-self.samples[arm][-1][0] < FRESH:
            raise ValueError('控制器参考反馈过期：'+arm)
        if arm not in self.action_states or any(s in (0,1,2,3) for s in self.action_states[arm][1]):
            raise ValueError('控制器动作未停止或状态未知：'+arm)
        _, reference, actual, velocity = self.samples[arm][-1]
        if any(k not in measured or not math.isfinite(measured[k]) or abs(actual[k]-measured[k]) > .01 for k in names(arm)):
            raise ValueError('控制器与关节实测反馈不一致：'+arm)
        return reference, actual, velocity

    def begin(self, measured, limits, now, tolerances=None):
        targets, baseline = {}, {}
        for arm in ('left','right'):
            reference, actual, velocity = self.current(arm, measured, now)
            recent = [s for s in self.samples[arm] if 0 <= now-s[0] <= .3]
            if len(recent) < 3 or recent[-1][0]-recent[0][0] < .15-1e-8:
                raise ValueError('请等待控制器连续静止至少0.15秒：'+arm)
            if any(abs(v) > .001 for v in velocity.values()):
                raise ValueError('控制器参考仍在运动：'+arm)
            for key in names(arm):
                if (max(s[1][key] for s in recent)-min(s[1][key] for s in recent) > .001 or
                        max(s[2][key] for s in recent)-min(s[2][key] for s in recent) > .003):
                    raise ValueError('控制器尚未连续静止：'+arm)
                if not limits[key][0] <= reference[key] <= limits[key][1]:
                    raise ValueError('保持参考超出关节限制：'+key)
            bias = [reference[k]-measured[k] for k in names(arm)]
            if any(abs(v) > INITIAL_ERROR_LIMIT for v in bias):
                raise ValueError('保持误差过大，拒绝VR接管：'+arm)
            if tolerances is not None:
                values = tolerances.get(arm)
                if not isinstance(values,list) or len(values)!=7 or any(not math.isfinite(v) or v < 0 for v in values):
                    raise ValueError('无法核实控制器路径容差：'+arm)
                if any(t > 0 and abs(e)+ERROR_CHANGE_LIMIT >= t for t,e in zip(values,bias)):
                    raise ValueError('保持偏差接近控制器路径容差：'+arm)
            targets[arm] = [reference[k] for k in names(arm)]
            baseline[arm] = bias
        self.targets, self.baseline = targets, baseline
        self.plans = {arm:dict(start=list(q),end=list(q),at=now) for arm,q in targets.items()}
        self.sent = dict.fromkeys(targets,now)
        self.history = {arm:collections.deque([dict(start=list(q),end=list(q),at=now)],maxlen=100) for arm,q in targets.items()}

    def matches_reference(self, arm, reference, at):
        history=list(self.history[arm])
        for index,plan in enumerate(history):
            until=history[index+1]['at'] if index+1<len(history) else float('inf')
            # Controller stamps, receipt age, and local transport differ by at
            # most this bounded window. Old path values do not remain authority.
            if at+.03 < plan['at'] or at-.03 > until:continue
            def point(t):
                factor=min(1.,max(0.,(t-plan['at'])/PERIOD))
                return [a+factor*(b-a) for a,b in zip(plan['start'],plan['end'])]
            a=point(max(plan['at'],at-.03));b=point(min(until,at+.03))
            q=[reference[k] for k in names(arm)]
            delta=[y-x for x,y in zip(a,b)];length=sum(v*v for v in delta)
            factor=min(1.,max(0.,sum((v-x)*d for v,x,d in zip(q,a,delta))/length)) if length else 0.
            if max(abs(v-(x+factor*d)) for v,x,d in zip(q,a,delta)) <= .003:return True
        return False

    def check(self, measured, now):
        if set(self.targets) != {'left','right'}:
            raise ValueError('尚未取得保持参考')
        for arm in ('left','right'):
            reference, actual, velocity = self.current(arm,measured,now)
            if not self.matches_reference(arm,reference,self.samples[arm][-1][0]):
                raise ValueError('外部控制器参考发生变化：'+arm)
            for i,key in enumerate(names(arm)):
                if abs((self.targets[arm][i]-measured[key])-self.baseline[arm][i]) > ERROR_CHANGE_LIMIT:
                    raise ValueError('保持跟踪误差发生变化：'+key)

    def predicted(self, arm, now):
        plan = self.plans[arm]
        fraction = min(1.,max(0.,(now-plan['at'])/PERIOD))
        return [a+fraction*(b-a) for a,b in zip(plan['start'],plan['end'])]

    def prepare(self, velocities, measured, limits, now):
        self.check(measured,now)
        result = {}
        for arm, velocity in velocities.items():
            if arm not in self.targets or len(velocity)!=7 or any(not math.isfinite(v) for v in velocity):
                raise ValueError('VR缺少七轴有限速度')
            elapsed = min(PERIOD,max(0.,now-self.sent[arm]))
            start = self.predicted(arm,now)
            end = [q+v*elapsed for q,v in zip(self.targets[arm],velocity)]
            for i,key in enumerate(names(arm)):
                lo,hi,speed = limits[key]; speed=min(speed,.3)
                if abs(velocity[i]) > speed+1e-8 or abs(end[i]-start[i]) > speed*PERIOD+1e-8:
                    raise ValueError('保持参考增量速度超限：'+key)
                if not lo<=start[i]<=hi or not lo<=end[i]<=hi:
                    raise ValueError('保持参考目标超出限制：'+key)
                if abs((end[i]-measured[key])-self.baseline[arm][i]) > ERROR_CHANGE_LIMIT:
                    error = end[i]-measured[key]
                    raise ValueError(f'保持参考偏差增长超限：{key} target={end[i]:.4f} actual={measured[key]:.4f} baseline={self.baseline[arm][i]:.4f} change={error-self.baseline[arm][i]:.4f} rad')
            result[arm] = dict(start=start,end=end,at=now)
        return result

    def confirm(self, proposal, measured, now):
        self.check(measured,now)
        for arm,plan in proposal.items():
            for key in ('start','end'):
                if any(abs((value-measured[name])-self.baseline[arm][i]) > ERROR_CHANGE_LIMIT
                       for i,(name,value) in enumerate(zip(names(arm),plan[key]))):
                    raise ValueError('碰撞检查后保持参考偏差增长：'+arm)
            if any(abs(a-b) > .001 for a,b in zip(self.predicted(arm,now),plan['start'])):
                return False
        return True

    def prepare_positions(self, targets, measured, limits, now):
        """Bound an absolute nominal IK solution; never integrate measured bias.

        A stalled actuator consumes the soft tracking budget and stops outward
        progress. The original signed 0.02 rad fault check remains authoritative.
        Scaling the complete candidate retains coordinated joint progress.
        """
        self.check(measured, now)
        result, factor = {}, 1.
        for arm, goal in targets.items():
            if arm not in self.targets or len(goal) != 7 or any(not math.isfinite(v) for v in goal):
                raise ValueError('官方IK缺少七轴有限目标')
            start = self.predicted(arm, now)
            elapsed = min(PERIOD, max(0., now-self.sent[arm]))
            for i, key in enumerate(names(arm)):
                low, high, speed = limits[key]
                if not low <= goal[i] <= high or not low <= start[i] <= high:
                    raise ValueError('官方IK目标超出关节限制：'+key)
                delta = goal[i]-start[i]
                if not delta: continue
                factor = min(factor, min(speed, .3)*elapsed/abs(delta))
                error = start[i]-measured[key]-self.baseline[arm][i]
                headroom = .015-math.copysign(1., delta)*error
                factor = min(factor, max(0., headroom)/abs(delta))
            result[arm] = dict(start=start, end=list(goal), at=now)
        for plan in result.values():
            plan['end'] = [a+factor*(b-a) for a,b in zip(plan['start'],plan['end'])]
        return result

    def commit(self, arm, plan, now):
        self.targets[arm] = list(plan['end'])
        self.plans[arm] = dict(start=list(plan['start']),end=list(plan['end']),at=now)
        self.sent[arm] = now
        self.history[arm].append(dict(self.plans[arm]))
