function extractMovementsInOrder(cppCode) {
  const orderedMovements = [];

  const movementRegex = /chassis\s*\.\s*(moveToPose|moveToPoint|turnToHeading|turnToPoint|moveDistance)\s*\(([\s\S]*?)\)\s*\.waitUntilDone\(\)/g;

  let match;
  while ((match = movementRegex.exec(cppCode)) !== null) {
    const funcName = match[1];
    const rawArgs = match[2];

    // Remove optional struct starting from first '{'
    const trimmedArgs = rawArgs.split('{')[0];

    // Clean up arguments
    const args = trimmedArgs
      .split(',')
      .map(arg => arg.trim())
      .filter(arg => arg.length > 0);

    // Add units depending on function
    let formatted = '';

    switch (funcName) {
      case 'moveToPose':
        if (args.length >= 3) {
          formatted = `${funcName}: ${args[0]} in, ${args[1]} in, ${args[2]} deg`;
        }
        break;
      case 'moveToPoint':
        if (args.length >= 2) {
          formatted = `${funcName}: ${args[0]} in, ${args[1]} in`;
        }
        break;
      case 'turnToPoint':
        if (args.length >= 2) {
          formatted = `${funcName}: ${args[0]} in, ${args[1]} in`;
        }
        break;
      case 'turnToHeading':
        if (args.length >= 1) {
          formatted = `${funcName}: ${args[0]} deg`;
        }
        break;
      case 'moveDistance':
        if (args.length >= 1) {
          formatted = `${funcName}: ${args[0]} in`;
        }
        break;
    }

    if (formatted) {
      orderedMovements.push(formatted);
    }
  }

  return orderedMovements;
}

// Example usage
const cppAutonCode = `
void auton::elims_test_2() {
  twoWheelOdometry.setPose({-55.25, 16.5, 90}, false);

  chassis
      .moveToPose(-26, 18, 80,
                  {
                      .voltMin = 10,
                      .exitRange = 1,
                      .lead = 0.4,
                  })
      .waitUntilDone();

  chassis.moveToPoint(-18, 30, {.voltMin = 40, .exitRange = 1}).waitUntilDone();

  chassis
      .moveToPose(-5, 44, 75,
                  {
                      .voltMax = 40,
                      .exitRange = 1,
                      .lead = 0.4,
                  })
      .waitUntilDone();

  chassis.moveToPoint(-24, 36, {.forwards = false, .voltMin = 60, .exitRange = 1}).waitUntilDone();

  chassis.moveToPoint(-50, 46.5, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  chassis.turnToHeading(270, {.voltMax = 60, .exitRange = 1}).waitUntilDone();

  chassis.moveDistance(4, {.exitRange = 1, .angularCorrection = false}).waitUntilDone();

  chassis.moveToPoint(-38, 50, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  chassis.turnToHeading(90, {.voltMax = 60, .exitRange = 1}).waitUntilDone();

  chassis.moveDistance(6, {.exitRange = 1, .angularCorrection = false}).waitUntilDone();
}
`;

const movements = extractMovementsInOrder(cppAutonCode);
console.log(movements.join('\n'));
