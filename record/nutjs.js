const {mouse, straightTo, Point, Button, keyboard, Key, clipboard, screen, Region} = require('@nut-tree/nut-js');
mouse.config.mouseSpeed = 50000;
keyboard.config.autoDelayMs = 2;

const sleep = ms => new Promise(resolve => setTimeout(resolve, ms));

async function goto(x, y, sleepTime = 50) {
  await mouse.move(straightTo(new Point(x, y)));
  await sleep(sleepTime);
}

async function dragto(x, y, sleepTime = 50) {
  await mouse.pressButton(Button.LEFT);
  await sleep(sleepTime);
  await goto(x, y);
  await sleep(sleepTime);
  await mouse.releaseButton(Button.LEFT);
}

async function click(num = 1, interval = 100) {
  for (let i = 0; i < num; i++) {
    await mouse.leftClick();
    await sleep(interval);
  }
}

async function multiClick(num = 3) {
  for (let i = 0; i < num; i++) {
    await mouse.pressButton(Button.LEFT);
    await sleep(100);
    await mouse.releaseButton(Button.LEFT);
    await sleep(100);
  }
}

async function doubleClick() {
  await mouse.doubleClick(Button.LEFT);
}

async function rightClick() {
  await mouse.rightClick();
  await sleep(100);
}

async function type(key, modifiers, sleepTime) {
  if (modifiers != undefined) {
    for (const modifier of modifiers) {
      await keyboard.pressKey(modifier);
    }
  }

  await sleep(10);
  await keyboard.type(key);
  await sleep(10);

  if (modifiers != undefined) {
    for (const modifier of modifiers) {
      await keyboard.releaseKey(modifier);
    }
  }

  await sleep(sleepTime);
}

async function waitUntilMouseMovement(timeout) {
  let { x, y } = await mouse.getPosition();
  let i = 0;
  while (true) {
    if (i > (timeout/10)) process.exit();
    const position = await mouse.getPosition();
    if (position.x != x || position.y != y) break;
    i++;
    await sleep(10);
  }
}

async function getClipboard() {
  return await clipboard.getContent();
}

async function setClipboard(newContent) {
  await clipboard.setContent(newContent);
}

async function screenshot(outfile) {
  await screen.capture(outfile);
}

module.exports = {
  goto, dragto, click, type, waitUntilMouseMovement, Key, rightClick, getClipboard, setClipboard, screenshot, multiClick, doubleClick, keyboard
};