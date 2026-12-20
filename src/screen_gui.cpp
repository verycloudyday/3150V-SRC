#include "screen_gui.hpp"
#include "vex.h"

/*---------------------------------------------------------------------------*/
/*                               Auton Selector                              */
/*                                                                           */
/*  Brain screen is 480 x 240.                                               */
/*  Right column, top to bottom: TEST, CALIBRATE, then the 4 autos           */
/*  (top auto = AutoSelectorVal 1, bottom auto = 4).                         */
/*  Left side: selected auto + CONFIRM, or live sensor values in TEST mode.  */
/*---------------------------------------------------------------------------*/

// ---- Rename your autos here (index 0 = top auto = AutoSelectorVal 1) ----
const char *AutoNames[AUTO_COUNT] = {"CLOSE", "FAR", "BLANK", "SKILLS"};

// Pastel fill colour for each auto block (same order as AutoNames)
static const char *AutoColours[AUTO_COUNT] = {
    "#FFB3BA",
    "#FFDFBA",
    "#BAFFC9",
    "#BAE1FF",
};

static const char *TEST_COLOUR = "#FFF3B0";      // pastel butter yellow
static const char *CALIBRATE_COLOUR = "#DCDCE6"; // soft grey

static const char *BG_COLOUR = "#1E1E2E";      // dark charcoal background
static const char *PANEL_COLOUR = "#2A2A3C";   // slightly lighter panel
static const char *TEXT_DARK = "#2B2B3A";      // text on pastel blocks
static const char *TEXT_LIGHT = "#F2F2F7";     // text on dark background
static const char *TEXT_MUTED = "#8C8CA6";     // labels / secondary text
static const char *CONFIRM_COLOUR = "#D7BAFF"; // pastel lavender
static const char *DISABLED_COLOUR = "#4A4A5E";

// ---- Right column layout ----
// Items: 0 = TEST, 1 = CALIBRATE, 2..5 = the autos
static const int ITEM_COUNT = 2 + AUTO_COUNT;
static const int ITEM_TEST = 0;
static const int ITEM_CALIBRATE = 1;

static const int BLOCK_X = 300;
static const int BLOCK_W = 170;
static const int UTIL_H = 26;      // TEST / CALIBRATE height
static const int AUTO_H = 38;      // auto block height
static const int BLOCK_GAP = 5;
static const int SECTION_GAP = 10; // space between CALIBRATE and the first auto
static const int BLOCK_TOP = 3;

// ---- Left side layout ----
static const int LEFT_X = 15;
static const int LEFT_W = 260;
static const int PANEL_Y = 3;
static const int PANEL_H = 162;
static const int CONFIRM_Y = 173;
static const int CONFIRM_H = 64;

int AutoSelectorVal;

static bool testMode = false;       // left side shows live values instead of the selected auto
static bool calibrateFlashing = false;
static uint32_t calibratedAtMs = 0; // when CALIBRATE was pressed (for the "ZEROED" flash)
static uint32_t lastValuesMs = 0;
static bool wasPressing = false;

static int itemY(int item)
{
  if (item <= ITEM_CALIBRATE)
    return BLOCK_TOP + item * (UTIL_H + BLOCK_GAP);
  int autosTop = BLOCK_TOP + 2 * UTIL_H + BLOCK_GAP + SECTION_GAP;
  return autosTop + (item - 2) * (AUTO_H + BLOCK_GAP);
}

static int itemH(int item) { return item <= ITEM_CALIBRATE ? UTIL_H : AUTO_H; }

// Prints text centred inside a box, without painting over the box's fill
static void printCentred(const char *text, int x, int y, int w, int h)
{
  int tw = Brain.Screen.getStringWidth(text);
  int th = Brain.Screen.getStringHeight(text);
  Brain.Screen.printAt(x + (w - tw) / 2, y + (h + th) / 2 - 3, false, "%s", text);
}

static void drawItem(int item)
{
  int y = itemY(item);
  int h = itemH(item);

  const char *fill;
  const char *label;
  bool selected;
  if (item == ITEM_TEST)
  {
    fill = TEST_COLOUR;
    label = "TEST";
    selected = testMode;
  }
  else if (item == ITEM_CALIBRATE)
  {
    fill = CALIBRATE_COLOUR;
    label = calibrateFlashing ? "ZEROED" : "CALIBRATE";
    selected = calibrateFlashing;
  }
  else
  {
    int a = item - 2;
    fill = AutoColours[a];
    label = AutoNames[a];
    selected = !testMode && AutoSelectorVal == a + 1;
  }

  // Selected: white outline. Otherwise the outline matches the background (invisible).
  Brain.Screen.setPenWidth(3);
  Brain.Screen.setPenColor(selected ? TEXT_LIGHT : BG_COLOUR);
  Brain.Screen.setFillColor(fill);
  Brain.Screen.drawRectangle(BLOCK_X, y, BLOCK_W, h);

  Brain.Screen.setFont(item <= ITEM_CALIBRATE ? monoM : monoL);
  Brain.Screen.setPenColor(TEXT_DARK);
  printCentred(label, BLOCK_X, y, BLOCK_W, h);

  // Small arrow to the left of the active block (drawn in the background colour to erase it)
  int cy = y + h / 2;
  Brain.Screen.setPenWidth(1);
  Brain.Screen.setPenColor(selected ? TEXT_LIGHT : BG_COLOUR);
  for (int i = 0; i < 8; i++)
    Brain.Screen.drawLine(BLOCK_X - 16 + i, cy - (8 - i), BLOCK_X - 16 + i, cy + (8 - i));
}

static void drawRightColumn(void)
{
  for (int i = 0; i < ITEM_COUNT; i++)
    drawItem(i);
}

static void clearLeft(void)
{
  Brain.Screen.setPenWidth(0);
  Brain.Screen.setPenColor(BG_COLOUR);
  Brain.Screen.setFillColor(BG_COLOUR);
  Brain.Screen.drawRectangle(0, 0, BLOCK_X - 20, 240);
}

// ---------------- Auto view: selected auto + CONFIRM ----------------
static void drawAutoPanel(void)
{
  clearLeft();

  Brain.Screen.setFillColor(PANEL_COLOUR);
  Brain.Screen.drawRectangle(LEFT_X, PANEL_Y, LEFT_W, PANEL_H);

  Brain.Screen.setFont(monoM);
  Brain.Screen.setPenColor(TEXT_MUTED);
  Brain.Screen.printAt(LEFT_X + 14, 30, false, "AUTON SELECT");

  Brain.Screen.setFont(monoS);
  Brain.Screen.printAt(LEFT_X + 14, 66, false, "SELECTED");

  bool ready = AutoSelectorVal >= 1 && AutoSelectorVal <= AUTO_COUNT;
  Brain.Screen.setFont(monoXL);
  if (ready)
  {
    Brain.Screen.setPenColor(AutoColours[AutoSelectorVal - 1]);
    Brain.Screen.printAt(LEFT_X + 14, 112, false, "%s", AutoNames[AutoSelectorVal - 1]);
    Brain.Screen.setFont(monoS);
    Brain.Screen.setPenColor(TEXT_MUTED);
    Brain.Screen.printAt(LEFT_X + 14, 145, false, "Slot %d", AutoSelectorVal);
  }
  else
  {
    Brain.Screen.setPenColor(TEXT_MUTED);
    Brain.Screen.printAt(LEFT_X + 14, 112, false, "NONE");
    Brain.Screen.setFont(monoS);
    Brain.Screen.printAt(LEFT_X + 14, 145, false, "Select Auto ->");
  }

  // Confirm button (greyed out until an auto is picked)
  Brain.Screen.setPenColor(BG_COLOUR);
  Brain.Screen.setFillColor(ready ? CONFIRM_COLOUR : DISABLED_COLOUR);
  Brain.Screen.drawRectangle(LEFT_X, CONFIRM_Y, LEFT_W, CONFIRM_H);
  Brain.Screen.setFont(monoL);
  Brain.Screen.setPenColor(ready ? TEXT_DARK : TEXT_MUTED);
  printCentred("CONFIRM", LEFT_X, CONFIRM_Y, LEFT_W, CONFIRM_H);
}

// ---------------- Test view: live sensor values ----------------
static const int COL1 = LEFT_X + 14;
static const int COL2 = LEFT_X + 136;
static const int VAL_OFFSET = 30; // value starts this far right of its label

static void drawTestLabels(void)
{
  clearLeft();

  Brain.Screen.setFillColor(PANEL_COLOUR);
  Brain.Screen.drawRectangle(LEFT_X, PANEL_Y, LEFT_W, 234);

  Brain.Screen.setFont(monoM);
  Brain.Screen.setPenColor(TEXT_MUTED);
  Brain.Screen.printAt(COL1, 30, false, "LIVE VALUES");

  Brain.Screen.setFont(monoS);
  Brain.Screen.printAt(COL1, 54, false, "DRIVE (deg)");
  Brain.Screen.printAt(COL1, 126, false, "GYRO (deg)");
  Brain.Screen.printAt(COL2, 126, false, "CHAINBAR (deg)");
  Brain.Screen.printAt(COL1, 176, false, "LIFT (deg)");
  Brain.Screen.printAt(COL1, 226, false, "Select an auto to go back");

  Brain.Screen.setFont(monoM);
  Brain.Screen.printAt(COL1, 76, false, "LF");
  Brain.Screen.printAt(COL2, 76, false, "RF");
  Brain.Screen.printAt(COL1, 98, false, "LB");
  Brain.Screen.printAt(COL2, 98, false, "RB");
  Brain.Screen.printAt(COL1, 198, false, "L");
  Brain.Screen.printAt(COL2, 198, false, "R");
}

// Printed opaque over the panel colour at a fixed width, so values update without flicker
static void printValue(int x, int y, double v)
{
  Brain.Screen.printAt(x, y, true, "%7.1f", v);
}

static void drawTestValues(void)
{
  Brain.Screen.setFont(monoM);
  Brain.Screen.setPenColor(TEXT_LIGHT);
  Brain.Screen.setFillColor(PANEL_COLOUR);

  printValue(COL1 + VAL_OFFSET, 76, LF.position(degrees));
  printValue(COL2 + VAL_OFFSET, 76, RF.position(degrees));
  printValue(COL1 + VAL_OFFSET, 98, LB.position(degrees));
  printValue(COL2 + VAL_OFFSET, 98, RB.position(degrees));

  printValue(COL1, 148, Gyro.heading(degrees));
  printValue(COL2, 148, chainbar.position(degrees));

  printValue(COL1 + VAL_OFFSET, 198, liftL.position(degrees));
  printValue(COL2 + VAL_OFFSET, 198, liftR.position(degrees));
}

static void drawLeft(void)
{
  if (testMode)
  {
    drawTestLabels();
    drawTestValues();
  }
  else
    drawAutoPanel();
}

// ---------------- Calibrate: zero drive, lift, chainbar and gyro heading ----------------
static void calibrateAll(void)
{
  LF.resetPosition();
  LB.resetPosition();
  RF.resetPosition();
  RB.resetPosition();
  liftL.resetPosition();
  liftR.resetPosition();
  chainbar.resetPosition();
  Gyro.setHeading(0, degrees);
}

// ---------------- Public ----------------
void DisplayAutoSelector(void)
{
  Brain.Screen.setPenWidth(0);
  Brain.Screen.setFillColor(BG_COLOUR);
  Brain.Screen.setPenColor(BG_COLOUR);
  Brain.Screen.drawRectangle(0, 0, 480, 240);

  drawLeft();
  drawRightColumn();
}

static int itemAt(int x, int y)
{
  if (x < BLOCK_X || x > BLOCK_X + BLOCK_W)
    return -1;
  for (int i = 0; i < ITEM_COUNT; i++)
  {
    int iy = itemY(i);
    if (y >= iy && y <= iy + itemH(i))
      return i;
  }
  return -1;
}

bool AutoSelectorUpdate(void)
{
  uint32_t now = vex::timer::system();
  bool pressing = Brain.Screen.pressing();
  bool tapped = pressing && !wasPressing; // react once per tap
  wasPressing = pressing;

  if (tapped)
  {
    int x = Brain.Screen.xPosition();
    int y = Brain.Screen.yPosition();
    int item = itemAt(x, y);

    if (item == ITEM_TEST)
    {
      testMode = true;
      DisplayAutoSelector();
    }
    else if (item == ITEM_CALIBRATE)
    {
      calibrateAll();
      calibrateFlashing = true;
      calibratedAtMs = now;
      drawItem(ITEM_CALIBRATE);
      if (testMode)
        drawTestValues();
    }
    else if (item >= 2)
    {
      AutoSelectorVal = item - 1;
      testMode = false;
      DisplayAutoSelector();
    }
    else if (!testMode && AutoSelectorVal != 0 &&
             x >= LEFT_X && x <= LEFT_X + LEFT_W &&
             y >= CONFIRM_Y && y <= CONFIRM_Y + CONFIRM_H)
    {
      return true; // CONFIRM pressed
    }
  }

  // "ZEROED" shows on the CALIBRATE block for 1 second
  if (calibrateFlashing && now - calibratedAtMs > 1000)
  {
    calibrateFlashing = false;
    drawItem(ITEM_CALIBRATE);
  }

  // Live values refresh 10 times a second
  if (testMode && now - lastValuesMs >= 100)
  {
    lastValuesMs = now;
    drawTestValues();
  }

  return false;
}

void DisplayAutoConfirmed(void)
{
  Brain.Screen.setPenWidth(0);
  Brain.Screen.setFillColor(BG_COLOUR);
  Brain.Screen.setPenColor(BG_COLOUR);
  Brain.Screen.drawRectangle(0, 0, 480, 240);

  const char *name = "NONE";
  const char *colour = TEXT_MUTED;
  if (AutoSelectorVal >= 1 && AutoSelectorVal <= AUTO_COUNT)
  {
    name = AutoNames[AutoSelectorVal - 1];
    colour = AutoColours[AutoSelectorVal - 1];
  }

  Brain.Screen.setFont(monoM);
  Brain.Screen.setPenColor(TEXT_MUTED);
  printCentred("AUTO CONFIRMED", 0, 30, 480, 30);

  // Big block in the auto's colour
  Brain.Screen.setFillColor(colour);
  Brain.Screen.drawRectangle(90, 80, 300, 90);
  Brain.Screen.setFont(monoXL);
  Brain.Screen.setPenColor(TEXT_DARK);
  printCentred(name, 90, 80, 300, 90);
}
