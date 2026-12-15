'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const engineSource = fs.readFileSync(path.join(__dirname, '../football-engine-v1.js'), 'utf8');

function loadEngine() {
  const sandbox = {};
  vm.runInNewContext(engineSource, sandbox, { filename: 'football-engine-v1.js' });
  return sandbox.WorldOSFootballEngine;
}

function matchFixture() {
  const ratings = Object.fromEntries([
    'lowerMuscle', 'upperMuscle', 'coreStrength', 'flexibility',
    'neuromuscular', 'aerobic', 'anaerobic', 'recovery', 'reaction',
    'anticipation', 'spatial', 'composure', 'attention', 'risk',
    'learningRate', 'scan', 'accuracy',
  ].map(name => [name, 90]));
  const limbAbility = { motorCalibration: 90, muscleQuality: 90, armMuscleQuality: 90 };
  const limbCondition = { fatigue: 0, armFatigue: 0 };

  return {
    schema: 'worldos-football-match-input/v1',
    matchId: 'contract-test',
    teams: ['home', 'away'].map(teamId => ({
      teamId,
      players: Array.from({ length: 11 }, (_, index) => ({
        playerId: teamId + '-' + (index + 1),
        revision: '1',
        shirtNumber: index + 1,
        dominantFoot: index % 2 === 0 ? 'right' : 'left',
        physical: {
          heightCm: 180, massKg: 75, legLengthM: 0.90,
          maxHorizontalForceN: 900, maxBrakingForceN: 1000, maxSpeedMps: 9,
          jumpLaunchSpeedMps: 3, visualLatencySec: 0.12, motorLatencySec: 0.15,
          coreFovDeg: 150, detailRangeM: 30, memorySpanSec: 5,
        },
        abilities: { ...ratings, left: { ...limbAbility }, right: { ...limbAbility } },
        condition: {
          stamina: 100, stress: 0, fatigue: 0, lactateIndex: 0,
          left: { ...limbCondition }, right: { ...limbCondition },
        },
        experience: null,
      })),
    })),
  };
}

test('API v1 validates both lineups before preparing the 22 players', () => {
  const engine = loadEngine();
  assert.equal(engine.apiVersion, 1);
  assert.equal(engine.inputSchema, 'worldos-football-match-input/v1');
  assert.equal(engine.resultSchema, 'worldos-football-match-result/v1');
  assert.equal(engine.start(), false);
  assert.equal(engine.getView().ready, false);

  const invalid = matchFixture();
  invalid.teams[1].players[10].playerId = invalid.teams[0].players[0].playerId;
  assert.throws(() => engine.prepareMatch(invalid), /Duplicate player ID/);
  assert.equal(engine.getView().ready, false);
  assert.equal(engine.getView().players.length, 0);

  const input = matchFixture();
  const prepared = engine.prepareMatch(input);
  assert.equal(prepared.players, 22);
  assert.equal(prepared.matchId, input.matchId);
  input.teams[0].players[0].shirtNumber = 99;
  const view = engine.getView();
  assert.equal(view.players[0].no, 1);
  view.players[0].x = -1000;
  view.clock.score[0] = 9;
  assert.notEqual(engine.getView().players[0].x, -1000);
  assert.equal(engine.getView().clock.score[0], 0);
  assert.throws(() => engine.prepareMatch(matchFixture()), /Current match not finished/);
  assert.equal(engine.getMatchResult(), null);
});

test('stale timestamps do not let the clock count elapsed time twice', () => {
  const engine = loadEngine();
  engine.prepareMatch(matchFixture());
  assert.equal(engine.start(), true);
  assert.equal(engine.frame(1000), 0);
  assert.equal(engine.frame(1100), 2);
  assert.equal(engine.frame(1025), 0);
  assert.equal(engine.frame(1100), 0);
  assert.equal(engine.frame(1150), 1);
  assert.equal(engine.getView().clock.periodElapsed, 0.15);
});

test('pause, suspend and speed changes start a fresh timestamp segment', () => {
  const engine = loadEngine();
  engine.prepareMatch(matchFixture());
  engine.start();
  engine.frame(1000);
  assert.equal(engine.frame(1020), 0);
  assert.equal(engine.pause(), true);
  assert.equal(engine.frame(5000), 0);
  assert.equal(engine.resume(), true);
  assert.equal(engine.frame(5000), 0);
  assert.equal(engine.frame(5030), 1);
  engine.setSpeed(4);
  assert.equal(engine.frame(10000), 0);
  assert.equal(engine.frame(10100), 8);
  assert.throws(() => engine.setSpeed(3), /Unsupported clock speed/);
  assert.equal(engine.getView().clock.speed, 4);
  engine.suspend();
  assert.equal(engine.frame(25), 0);
  assert.equal(engine.frame(50), 2);
  assert.equal(engine.getView().clock.periodElapsed, 0.55);
});

test('high-speed frames stop exactly at both halves without returning a match result', () => {
  const engine = loadEngine();
  engine.prepareMatch(matchFixture());
  engine.setSpeed(64);
  assert.equal(engine.start(), true);
  let now = 0;
  assert.equal(engine.frame(now), 0);
  for (let period = 1; period <= 2; period++) {
    let steps = 0;
    while (engine.getView().clock.run && steps <= 54000) {
      now += 100;
      steps += engine.frame(now);
    }
    assert.equal(steps, 54000);
    assert.equal(engine.getView().clock.periodElapsed, 2700);
    assert.equal(engine.getView().clock.period, period);
    assert.equal(engine.frame(now + 60), 0);
    assert.equal(engine.getMatchResult(), null);
    if (period === 1) {
      assert.equal(engine.getView().clock.state, 'halftime');
      assert.equal(engine.start(), true);
      assert.equal(engine.frame(now += 250), 0);
    }
  }
  assert.equal(engine.getView().clock.state, 'clock-test-finished');
  assert.equal(engine.start(), false);
});
