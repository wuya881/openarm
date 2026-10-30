import {test} from 'node:test';
import assert from 'node:assert/strict';
import {jogSpeedDisplay} from './jog-speed.js';

const remote={collision_policy:'cap-50-v1',collision_slowdown_limit:.5,arm:'left',phase:'active',collision:{left:{fresh:true,effective_scale:.5}}};

test('selected speed is labelled as request and collision cap, never measured velocity',()=>{
 const display=jogSpeedDisplay(.05,remote,'left',true);
 assert.equal(display.request,'50 mm/s');
 assert.equal(display.nearLimit,'≤25 mm/s');
 assert.equal(display.collision,'50%');
 assert.equal(display.policy,'已启用 · 碰撞区最多 50%');
 const slower=jogSpeedDisplay(.01,{...remote,collision:{left:{fresh:true,effective_scale:.056}}},'left',true);
 assert.equal(slower.request,'10 mm/s');
 assert.equal(slower.nearLimit,'≤5 mm/s');
 assert.equal(slower.collision,'5.6%');
});

test('old, stale, disconnected or other-arm feedback cannot claim a live 50 percent policy',()=>{
 assert.equal(jogSpeedDisplay(.005,{},'left',true).policy,'50% 上限待更新 Ubuntu');
 assert.equal(jogSpeedDisplay(.005,remote,'left',false).policy,'50% 上限待连接或新鲜状态');
 assert.equal(jogSpeedDisplay(.005,{...remote,collision_policy:undefined},'left',true).collision,'等待本次点动反馈');
 assert.equal(jogSpeedDisplay(.005,remote,'right',true).collision,'等待本次点动反馈');
 assert.equal(jogSpeedDisplay(.005,{...remote,phase:'stopped'},'left',true).collision,'等待本次点动反馈');
 assert.equal(jogSpeedDisplay(.005,{...remote,collision:{left:{fresh:false,effective_scale:.5}}},'left',true).collision,'等待本次点动反馈');
 assert.equal(jogSpeedDisplay(.005,{...remote,collision:{left:{fresh:true,effective_scale:null}}},'left',true).collision,'等待本次点动反馈');
});
