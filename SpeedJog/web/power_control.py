"""Explicit one-shot requests to the installed AxisPower/2 lifecycle service.

No direct servo writes, remote process lookup, fallback launcher or forced exit.
An observer and the supervisor must independently agree on the owned instance.
"""
import json
import os
import secrets
import subprocess
import time

from ipc_link import power_snapshot, power_id


class PowerControl:
    def init_power(self, run, command):
        self.power_run = run
        self.power_command = command
        # Request correlation only; service authenticates the Linux operator.
        self.power_owner = secrets.token_hex(16)
        self.power_pending = False
        self.power_used = None
        self.power_uncertain = False

    def _power_sample(self):
        read = getattr(self.observation, 'power', None)
        if not read:
            return None
        try:
            return power_snapshot(read())
        except (ValueError, OSError, TypeError):
            return None

    def _matches_device(self, status, attached=False):
        d, _ = self.observation.view()
        c = d.get('controller', {})
        return (d.get('q') is not None and c.get('communication_ready') is True
                and c.get('pid') == status['pid'] and c.get('session') is attached
                and c.get('state') in (0, 1, 5))

    def power_view(self):
        with self.lock:
            denied = dict(can_on=False, can_off=False)
            if self.power_pending:
                return dict(denied, state='pending', message='正在等待电源操作回执')
            s = self._power_sample()
            if self.power_uncertain and (not s or s['revision'] == self.power_used):
                return dict(denied, state='unknown', message='未确认电源操作结果，不会重试')
            if not s:
                return dict(denied, state='unavailable', message='未收到受管电源状态')
            active = self.phase == 'connected'
            idle = (not self.reset_pending and not self.gripper_pending and self.owner is None
                    and not self._validating_point and not self._held_point and
                    s['revision'] != self.power_used)
            released = self.proc is None and self.phase in ('disconnected', 'error')
            still = (active and self.proc is not None and self.proc.poll() is None
                     and self.latest and time.monotonic()-self.received < .080
                     and self.latest['state'] in (1,5) and self.latest['stationary'] is True
                     and self.latest['token'] == self.token)
            status = dict(state=s['state'], revision=s['revision'], **denied)
            status['disabled_confirmed']=s['disabled_confirmed']
            if s['state'] == 'offline':
                status['can_on'] = bool(s['can_on'] and idle and released)
                status['message']='控制程序已退出；物理电源状态未知' if not s['disabled_confirmed'] else '已确认六轴下使能，控制程序已退出'
            elif s['state'] == 'running':
                status['can_off'] = bool(s['can_off'] and idle and (released or still)
                                         and self._matches_device(s, active))
            if not status['can_on'] and not status['can_off']:
                status['message'] = s['error'] or '等待停稳或释放其他控制会话'
            return status

    def _wait_power(self, check, timeout):
        until = time.monotonic() + timeout
        while True:
            with self.lock:
                s = self._power_sample()
                if s and check(s):
                    return
            if time.monotonic() >= until:
                raise ValueError('未收到匹配的实测回执，请核实现场状态')
            time.sleep(.03)

    def power_action(self, action, body):
        if (action not in ('on', 'off') or type(body) is not dict
                or set(body) != {'generation','revision'} or not power_id(body['revision'])):
            raise ValueError('电源操作参数无效')
        with self.lock:
            status = self.power_view()
            if (self.generation != body['generation'] or status.get('revision') != body['revision']
                    or not status['can_'+action]):
                raise ValueError('电源状态已变化或不可操作，请读取最新状态')
            self.power_pending = True
            self._pending_point = None
            if self.proc is not None:
                # Allowed only for our own idle session above. Closing the jog
                # transport never counts as disabling a drive or exiting the IPC.
                self.disconnect('正在释放空闲点动通道')
            else:
                self.generation = secrets.token_hex(12)
        try:
            if action == 'off':
                self._wait_power(lambda s: (s['revision'] == body['revision'] and s['can_off']
                    and s['state']=='running' and s['stationary']
                    and self._matches_device(s)), 1.5)
            request = dict(protocol='AxisPower/2', action=action, owner=self.power_owner,
                           revision=body['revision'], request=secrets.token_hex(16))
            options = {'creationflags': subprocess.CREATE_NO_WINDOW} if os.name == 'nt' else {}
            with self.lock:
                self.power_used = body['revision']
                self.power_uncertain = True
            completed = self.power_run(self.power_command, input=json.dumps(request).encode(),
                                       stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                       timeout=110, **options)
            if not 0 < len(completed.stdout) <= 2048:
                raise ValueError('受管电源服务未确认操作')
            reply = json.loads(completed.stdout)
            if completed.returncode:
                raise ValueError(reply.get('error','受管电源服务未确认操作') if isinstance(reply,dict) else '无效电源回执')
            if (type(reply) is not dict or set(reply) != {'ok','request','revision'}
                    or reply.get('ok') is not True or reply['request'] != request['request']
                    or not power_id(reply['revision']) or reply['revision']==request['revision']):
                raise ValueError('电源回执不匹配')
            expected = 'running' if action=='on' else 'offline'
            def confirmed(s):
                if s['revision'] != reply['revision'] or s['state'] != expected:
                    return False
                if action == 'off':
                    return s['pid']==0 and s['disabled_confirmed'] is True
                return (s['owner'] == self.power_owner and all(s['axes_enabled'])
                        and self._matches_device(s)
                        and self.observation.view()[0].get('controller',{}).get('ready') is True)
            self._wait_power(confirmed, 2.5)
            with self.lock:
                self.power_uncertain = False
            return dict(ok=True,state=expected)
        except (OSError,subprocess.TimeoutExpired,TypeError,ValueError) as exc:
            raise ValueError('电源操作未确认：'+str(exc)+'。不会自动重试。') from exc
        finally:
            with self.lock:
                self.power_pending = False
                self.generation = secrets.token_hex(12)
                self.lock.notify_all()
