"""Static integration invariants, no controller process/device opened."""
from pathlib import Path
import hashlib,re
root=Path(__file__).resolve().parents[1]
old=(root/'baseline/controller/main.cpp').read_text()
new=(root/'controller/main.cpp').read_text()
def definitions(s):
    return s[s.index('/*Offsets for PDO entries*/'):s.index('static unsigned int counter')]
assert definitions(old)==definitions(new),'PDO registration changed'
assert 'teach_cycle(' not in new
assert 'taskb_io.tick' not in new
assert new.count('speed_jog_tick(')==1
assert new.index('speed_jog_tick(')<new.index('speed_gripper_begin(')<new.index('const bool sent=ecrt_domain_queue(domain1)')
assert new.index('const bool sent=ecrt_domain_queue(domain1)')<new.index('speed_gripper_finish(')
assert new.count('speed_gripper_begin(')==1 and new.count('speed_gripper_finish(')==1
assert new.count('set_gripper_digital_output(')==1 # legacy helper definition only; no old writer
assert 'startup::same_output_map(io_offsets,11)' in new
assert 'offset.modes_of_operation[j]!=base+13' in new
assert 'memcpy(domain1_pd+84,initial.io.data(),8)' in new
assert 'memcpy(domain1_pd+101,initial.io.data()+8,10)' in new
assert '0x0080' not in new and 'shangdian' not in new and 'flag2' not in new
sequence=(root/'controller/startup.hpp').read_text(encoding='utf-8')
assert sequence.count('command(0x0080)')==1
assert 'startup::Sequence startup_seq(initial)' in new
assert 'initial.initial_word(j)' in new
assert 'step.words[j]' in new and 'step.track' in new
assert new.count('startup_seq.observe_running(')==1
assert new.count('sequence.confirm_runtime_recovery(sample)')==1
recovery=new[new.index('struct RuntimeRecoveryContext'):new.index('if(speed_jog_tick(')]
assert all(token not in recovery for token in ('EC_WRITE_', 'command(', 'ecrt_master_send', '0x0080', '0x000f'))
assert 'recovery_sample_valid(context.sample)&&!speed_power_active()' in recovery
assert 'teaching_targets,&recovery)' in new
assert 'speed_startup_feedback(startup_seq.feedback_diagnostic())' in new
for routine,following in [('void check_domain1_state(void)','void check_master_state(void)'),('void check_master_state(void)','void check_slave_config_states')]:
    assert 'printf(' not in new[new.index(routine):new.index(following)]
assert 'startup_seq.phase()==startup::Phase::Blocked && complete && feedback_fresh' in new
assert new.index('startup::acquire(master,observed')<new.index('ecrt_master_reserve(master)')<new.index('startup::acquire(master,initial')<new.index('ecrt_master_activate(master)')
assert new.index('initial.actual[j]')<new.index('cyclic_task(initial)')
assert 'startup_seq.confirmed() && !speed_power_active() && teach_parameters_ready' in new
assert 'speed_power_tick(sampled_us' in new and 'speed_power_exit_ready(axis_clock_us())' in new
assert new.count('offset.ctrl_word[j],power_step.word')==1
assert 'speed_power_active())NeedPowerOn=false' in new
power=(root/'controller/power_service.cpp').read_text(encoding='utf-8')
assert 'kill(' not in power and 'SIGTERM' not in power and 'SIGKILL' not in power
assert 'disabled_confirmed' in power
assert 'startup_seq.failed_send()' in new
probe=(root/'controller/startup.cpp').read_text(encoding='utf-8')
assert 'ecrt_master_sdo_upload(' in probe
assert all(token not in probe for token in ('sdo_download','EC_WRITE_', 'ecrt_master_activate','ecrt_master_send','ecrt_master_reserve'))
assert 'domain1_state.working_counter==24' in new
assert 'before_write-sampled_us<=3000' in new
entry=new[new.index('int start_controller()'):]
assert entry.index('speed_reset_prepare(')<entry.index('result=StartEC()')
assert 'speed_reset_run(reset_listener,speed_operator_uid())' in entry
assert entry.index('speed_gripper_prepare_server(')<entry.index('result=StartEC()')
assert 'SpeedGripperMapping{0x01,0,1}' in entry
assert 'speed_gripper_run_server(gripper_listener,speed_operator_uid())' in entry
print('PASS original PDO registration, single cyclic jog/gripper writer, bit-0 mapping, ACK after send, no legacy trajectory/IO route, independent live startup and measured first frame')
