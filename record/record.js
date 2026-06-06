const { goto, dragto, click, type, waitUntilMouseMovement, Key, rightClick, getClipboard, screenshot, multiClick, doubleClick, keyboard, setClipboard } = require('./nutjs');
const sleep = ms => new Promise(resolve => setTimeout(resolve, ms));
const { spawn } = require('child_process');
const fs = require('fs');
const sendFiles = require('./slack');

async function goToApplication(name) {
  spawn('open', ['/Applications/' + name + '.app'], { stdio: ['inherit', 'inherit', 'inherit'] });
  await sleep(200);
}

async function run() {
  await sleep(500);

  let fullLog = new Date(Date.now()).toLocaleString() + '\n';
  let log = fullLog;

  // await type(Key.AudioPause);

  let step = 0;

  const proc = spawn('pros', ['terminal'], { stdio: ['inherit', 'pipe', 'pipe'] });

  proc.stdout.on('data', (chunk) => {
    chunk = chunk.toString().trim();
    console.log(chunk);
    fullLog += chunk + '\n';

    if (chunk == 'Established terminal connection') {
      step = 1;
    }

    if (chunk.startsWith('Temperatures:') ||
        chunk.startsWith('Battery Level:') ||
        chunk.startsWith('Autonomous Type:')) {
      step = 2;
      if (chunk.includes('\n')) {
        chunk = chunk.substring(0, chunk.indexOf('\n'));
      }
      log += chunk + '\n';
    }

    if (chunk.startsWith('Autonomous Duration:')) {
      if (chunk.includes('\n')) {
        chunk = chunk.substring(0, chunk.indexOf('\n'));
      }
      log += chunk + '\n';
      step = 3;
      proc.kill('SIGINT');
    }
  });

  while (step < 1) {
    await sleep(20);
  }

  // await type(Key.R, [Key.LeftShift, Key.LeftSuper]);

  await goToApplication("Camo Studio");

  while (step < 2) {
    await sleep(20);
  }

  await type(Key.R, [Key.LeftSuper]);

  while (step < 3) {
    await sleep(20);
  }

  await goToApplication("Visual Studio Code");
  await type(Key.D, [Key.LeftShift, Key.LeftSuper]);

  await goToApplication("Camo Studio");
  await sleep(1500);
  await type(Key.R, [Key.LeftSuper]);

  // await type(Key.AudioPause);

  const recentFile = fs.readdirSync('/Users/macbookairmain/Documents/VEX/High Stakes/Recordings').sort().at(-1);

  spawn('open', ['/Users/macbookairmain/Documents/VEX/High Stakes/Recordings/' + recentFile], { stdio: ['inherit', 'inherit', 'inherit'] });
  await sleep(1000);
  await type(Key.Space);

  // upload log and media to Slack

  fs.writeFileSync('/Users/macbookairmain/Documents/VEX/High Stakes/Recordings/' + recentFile.replace('.mov', '.txt'), fullLog);
  console.log('\n' + log);

  await sendFiles(log, [
    '/Users/macbookairmain/Documents/VEX/High Stakes/Recordings/' + recentFile,
    '/Users/macbookairmain/Documents/VEX/High Stakes/Recordings/' + recentFile.replace('.mov', '.txt')
  ]);
} run();