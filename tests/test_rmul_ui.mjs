import test from 'node:test';
import assert from 'node:assert/strict';
import {result, roundStatus, numberText} from '../web/match.js';
import {matchStatus, carLabel} from '../web/cross.js';

test('the recorded decision controls the result label',()=>{
  for(const [resultReason,label] of Object.entries({control:'控制度',damage:'攻击伤害',hp:'剩余血量',
    first_loss:'首次扣血较晚',shots:'总发弹量',first_shot:'首次发弹较早',forfeit:'对方判负'})){
    assert.equal(result({winner:'blue',resultReason,scores:[300,300]}),'蓝方胜出 · '+label);
  }
  assert.equal(result({resultReason:'draw'}),'本局平局');
  assert.equal(numberText({field:'ul1',scores:[null,null],referee:{hp:[100,130]}},1),130);
  assert.equal(numberText({heldSeconds:{red:42,blue:37}},0),'42 s');
  assert.equal(result({scores:[null,null],field:'uc'}),'计时结束');
});

test('formal status distinguishes roles, bonuses and independent sanctions',()=>{
  const r={role:'sentry',number:7,coins:100,supply_active:true,heal_rate:.33,highland:true,
    cooling_s:8.3,yellow_cards:1};
  assert.equal(carLabel([{team:0,referee:r}],0),'红07');
  assert.equal(roundStatus(r),'哨兵 7 · 100 金币 · 补给 33%/s · 高地防御 · 冷却 ×1.5 9s · 黄牌 ×1');
  assert.equal(matchStatus({weak:true,invulnerable:true,shield_s:4.7,power_cut_s:2}),
    '底盘断电 2.0s · 虚弱 · 返回补给区 · 无敌 5s');
  assert.equal(matchStatus({locked:true,lock_reason:'speed',permanent_lock:true}),'初速超限锁定至局末');
  assert.equal(matchStatus({ejected:true,dead:true}),'红牌罚下');
  assert.equal(roundStatus({}), '');
});
