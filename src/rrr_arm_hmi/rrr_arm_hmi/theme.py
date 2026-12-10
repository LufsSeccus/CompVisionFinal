"""ISA-101 "high performance HMI" palette and Qt stylesheet.

Rules applied:
* Neutral grey background; normal operation is shown in greys, not in colour.
* Saturated colour is reserved for abnormal situations (alarms) so that it
  pops out. Alarm colours are never used for anything else.
* Alarm priority is coded redundantly: colour + shape + text (colour-blind safe).
* Live values are dark text on a light field, always with units.
* The E-STOP is the only large red control and is always visible.
"""

# --- neutral greys -------------------------------------------------------------
BG = "#C8C8C8"            # screen background
PANEL = "#DCDCDC"         # group boxes
FIELD = "#F0F0F0"         # value fields
BORDER = "#9A9A9A"
TEXT = "#1E1E1E"
TEXT_DIM = "#5A5A5A"
EQUIP = "#6E6E6E"         # equipment drawing (arm links)
EQUIP_LIGHT = "#A8A8A8"
DISABLED = "#B4B4B4"

# --- state / information colours (muted, only where meaning is needed) -------
INFO_BLUE = "#1F4E9A"     # selected / target / operator setpoint
OK_DIM = "#3C6E47"        # used sparingly: "connected" text only

# --- alarm colours (reserved!) ------------------------------------------------
ALARM_HIGH = "#E00000"    # red      - priority 1
ALARM_MED = "#F2C200"     # yellow   - priority 2
ALARM_LOW = "#9A33CC"     # magenta  - priority 3
ALARM_COLORS = {1: ALARM_HIGH, 2: ALARM_MED, 3: ALARM_LOW}
ALARM_TEXT_ON = {1: "#FFFFFF", 2: "#000000", 3: "#FFFFFF"}
# shape code drawn next to alarm text: 1 = red square, 2 = yellow triangle, 3 = magenta circle
ALARM_SHAPES = {1: "square", 2: "triangle", 3: "circle"}

ESTOP_RED = "#C00000"
ESTOP_YELLOW = "#FFD200"

FONT_FAMILY = "DejaVu Sans, Segoe UI, Arial"
MONO_FAMILY = "DejaVu Sans Mono, Consolas, monospace"

STYLESHEET = f"""
QWidget {{
    background: {BG};
    color: {TEXT};
    font-family: {FONT_FAMILY};
    font-size: 10pt;
}}
QGroupBox {{
    background: {PANEL};
    border: 1px solid {BORDER};
    border-radius: 2px;
    margin-top: 14px;
    padding: 6px;
    font-weight: bold;
}}
QGroupBox::title {{
    subcontrol-origin: margin;
    left: 6px;
    padding: 0 4px;
    color: {TEXT_DIM};
}}
QGroupBox QWidget {{ background: {PANEL}; }}
QLabel[role="value"] {{
    background: {FIELD};
    border: 1px solid {BORDER};
    font-family: {MONO_FAMILY};
    font-size: 11pt;
    padding: 2px 6px;
    qproperty-alignment: 'AlignRight | AlignVCenter';
}}
QLabel[role="unit"] {{ color: {TEXT_DIM}; }}
QLabel[role="caption"] {{ color: {TEXT_DIM}; }}
QPushButton {{
    background: #E6E6E6;
    border: 1px solid {BORDER};
    border-radius: 2px;
    padding: 6px 10px;
    min-height: 22px;
    font-weight: bold;
}}
QPushButton:hover {{ background: #F2F2F2; }}
QPushButton:pressed {{ background: #BEBEBE; }}
QPushButton:checked {{ background: {INFO_BLUE}; color: white; }}
QPushButton:disabled {{ color: {DISABLED}; background: #D2D2D2; border-color: #BDBDBD; }}
QPushButton#estop {{
    background: {ESTOP_RED};
    color: white;
    border: 4px solid {ESTOP_YELLOW};
    border-radius: 6px;
    font-size: 15pt;
    font-weight: 900;
    min-height: 56px;
}}
QPushButton#estop:pressed {{ background: #8A0000; }}
QPushButton#estop:disabled {{ background: #9C6B6B; border-color: #C8B66E; color: #E0E0E0; }}
QDoubleSpinBox, QSpinBox, QLineEdit, QComboBox {{
    background: {FIELD};
    border: 1px solid {BORDER};
    padding: 3px;
    font-family: {MONO_FAMILY};
}}
QDoubleSpinBox:disabled, QLineEdit:disabled, QComboBox:disabled {{ color: {DISABLED}; }}
QTableWidget, QListWidget {{
    background: {FIELD};
    gridline-color: #CFCFCF;
    border: 1px solid {BORDER};
    selection-background-color: {INFO_BLUE};
    selection-color: white;
}}
QHeaderView::section {{
    background: {PANEL};
    border: 0px;
    border-right: 1px solid {BORDER};
    border-bottom: 1px solid {BORDER};
    padding: 3px;
    font-weight: bold;
}}
QTabWidget::pane {{ border: 1px solid {BORDER}; background: {PANEL}; }}
QTabBar::tab {{
    background: #D0D0D0; border: 1px solid {BORDER}; padding: 4px 14px; margin-right: 2px;
}}
QTabBar::tab:selected {{ background: {PANEL}; font-weight: bold; }}
QSlider::groove:horizontal {{ height: 6px; background: {FIELD}; border: 1px solid {BORDER}; }}
QSlider::handle:horizontal {{ width: 14px; margin: -6px 0; background: {EQUIP}; }}
QProgressBar {{
    background: {FIELD}; border: 1px solid {BORDER}; text-align: center; height: 14px;
}}
QProgressBar::chunk {{ background: {EQUIP_LIGHT}; }}
QToolTip {{ background: #FFFFE8; color: black; border: 1px solid {BORDER}; }}
"""
