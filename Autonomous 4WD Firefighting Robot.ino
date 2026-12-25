int readRawDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long t = pulseIn(ECHO_PIN, HIGH, 20000UL);
  if (t == 0) return 400;
  int cm = (int)(t / 58UL);
  return (cm < 2) ? 400 : cm;
}

int readMedianDistance() {
  int a = readRawDistance();
  if (a > max(OBSTACLE_CM, FIRE_STOP_CM)) return a;
  delay(12);
  int b = readRawDistance();
  delay(12);
  int c = readRawDistance();

  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

void recenterAndReadFront() {
  scanAngle = SCAN_CENTER;
  scanServo.write(SCAN_CENTER);
  delay(180);

  dist[0] = 400;
  dist[1] = readMedianDistance();
  dist[2] = 400;

  sideLeftHits = 0;
  sideRightHits = 0;
  if (dist[1] <= OBSTACLE_CM) {
    frontObsHits = 1;
    scanStep = 0;
    scanWaiting = true;
  } else {
    frontObsHits = 0;
    scanStep = 1;
    scanWaiting = false;
  }
  scanTimer = millis();
}

void updateScan() {
  const int angles[4] = {SCAN_CENTER, SCAN_LEFT, SCAN_CENTER, SCAN_RIGHT};
  const byte slots[4] = {1, 0, 1, 2};
  int target = angles[scanStep];
  unsigned long now = millis();

  if (scanWaiting) {
    if (now - scanTimer >= SCAN_PAUSE_MS) {
      byte slot = slots[scanStep];
      int d = readMedianDistance();
      dist[slot] = d;

      if (slot == 1) {
        if (d <= OBSTACLE_CM) {
          if (frontObsHits < 2) frontObsHits++;
          if (frontObsHits == 1) {
            scanTimer = now;
            return;
          }
        } else {
          frontObsHits = 0;
        }
      } else if (slot == 0) {
        if (ENABLE_SIDE_AVOID && d < SIDE_CM) {
          if (sideLeftHits < 2) sideLeftHits++;
        } else {
          sideLeftHits = 0;
        }
      } else if (slot == 2) {
        if (ENABLE_SIDE_AVOID && d < SIDE_CM) {
          if (sideRightHits < 2) sideRightHits++;
        } else {
          sideRightHits = 0;
        }
      }

      scanStep = (scanStep + 1) % 4;
      scanWaiting = false;
      scanTimer = now;
    }
    return;
  }

  if (now - scanTimer < SCAN_STEP_MS) return;
  scanTimer = now;

  if (scanAngle != target) {
    if (scanAngle < target) scanAngle = min(scanAngle + SCAN_STEP_DEG, target);
    else                    scanAngle = max(scanAngle - SCAN_STEP_DEG, target);
    scanServo.write(scanAngle);
  }

  if (scanAngle == target) {
    scanWaiting = true;
    scanTimer = now;
  }
}

bool obstacleAhead() {
  if (frontObsHits >= 2) return true;
  if (ENABLE_SIDE_AVOID && (sideLeftHits >= 2 || sideRightHits >= 2)) return true;
  return false;
}

void setPump(bool on) {
  pumpState = on;
  digitalWrite(PUMP_PIN, on ? PUMP_ON : PUMP_OFF);
}

void sweepHose(int minA, int maxA) {
  minA = constrain(minA, 0, 180);
  maxA = constrain(maxA, 0, 180);
  if (millis() - hoseTimer < 15) return;
  hoseTimer = millis();

  hoseAngle += hoseDir * 2;
  if (hoseAngle >= maxA) { hoseAngle = maxA; hoseDir = -1; }
  if (hoseAngle <= minA) { hoseAngle = minA; hoseDir = 1; }
  hoseServo.write(hoseAngle);
}

void stopSpray() {
  setPump(false);
  hoseAngle = HOSE_CENTER;
  hoseServo.write(HOSE_CENTER);
}

int hoseTarget() {
  if (fireL.on && fireC.on) return (HOSE_LEFT + HOSE_CENTER) / 2;
  if (fireR.on && fireC.on) return (HOSE_RIGHT + HOSE_CENTER) / 2;
  if (fireL.on && !fireR.on) return HOSE_LEFT;
  if (fireR.on && !fireL.on) return HOSE_RIGHT;
  return HOSE_CENTER;
}

bool anyFire() { return (fireL.on  fireC.on  fireR.on); }

void enterState(State s) {
  state = s;
  stateStart = millis();
  stopCar();
}