# target_config.py
# ALL tunable values live here. You should not need to edit L3_target_search.py.
#
# HSV note (OpenCV): H is 0-179, S and V are 0-255.
# Red wraps around the ends of the hue scale, so red usually needs TWO ranges
# (one near 0 and one near 179). Any color can have one or more ranges.

# ---------------------------------------------------------------------------
# TARGETS: your HSV values. Each range is ((H_min, S_min, V_min), (H_max, S_max, V_max)).
# A color can have more than one range (add another tuple to its "ranges" list).
# To change a color, edit its numbers here. To add or remove a color, add or remove a block.
# ---------------------------------------------------------------------------
TARGETS = [
    {
        "name": "RED",
        # Note: OpenCV hue only goes up to 179, so the 225 below acts as 179 (effective 120-179).
        "ranges": [((120, 80, 115), (225, 255, 255))],
    },
    {
        "name": "GREEN",
        "ranges": [((40, 100, 80), (115, 185, 200))],
    },
    {
        "name": "YELLOW",
        "ranges": [((5, 105, 110), (60, 255, 255))],
    },
]

# "any"    -> go to whichever remaining balloon it sees first
# "listed" -> find them strictly in the order listed above (RED, then GREEN, then YELLOW)
SEARCH_ORDER = "any"

# ---------------------------------------------------------------------------
# Search / tracking behavior (wheels)
# ---------------------------------------------------------------------------
# Search is "turn a little, stop, look". Turn rates are chassis rad/s (+ = left/counter-clockwise).
SEARCH_TURN      = 0.4  # Turn rate during each search step. Flip the sign to search the other way.
SEARCH_STEP_TIME = 0.5  # Seconds of turning per step. Each step should turn LESS than half the
                        # camera view, so nothing is skipped. If the robot barely moves, raise this.
SEARCH_LOOK_TIME = 0.5  # Seconds stopped between steps so the camera gets sharp, current frames
REACQUIRE_TURN   = 0.3  # Turn rate when turning BACK toward a target that slipped out of view
REACQUIRE_TIME   = 3.0  # Max seconds spent turning back before returning to the normal search
CENTER_MAX_TURN  = 0.4  # Cap on the turn rate while centering (stops it whipping past the target)
TURN_GAIN     = 1.1    # How hard to correct heading while centering (same idea as your -1.1*angle)
ANGLE_MARGIN  = 0.1    # Radians from image center (horizontal) that counts as "centered"
CENTER_FRAMES = 50      # Must stay centered (both axes) this many frames in a row before announcing
LOST_FRAMES   = 10     # Frames the locked target can vanish before going back to searching
CENTER_TIMEOUT = 8.0    # Max seconds spent centering ONE balloon before identifying it anyway
MIN_AREA      = 150    # Minimum blob area (pixels) to count as a balloon. Raise it to ignore noise.
ANNOUNCE_PAUSE = 8.0     # Seconds the robot holds still after a balloon is centered and identified.
                       # Make this long enough for the flywheel to spin up and fire.

# ---------------------------------------------------------------------------
# Pitch motor (L298N channel A). Pin numbers are BCM (GPIO) numbers.
# ---------------------------------------------------------------------------
PITCH_ENABLED  = True  # Set False to run the search code with the pitch motor disabled
DEBUG_PITCH    = True  # Print what the pitch motor is doing every frame while tracking (set False when done)
PITCH_IN1      = 25    # L298N IN1
PITCH_IN2      = 5     # L298N IN2
PITCH_EN       = 12    # L298N ENA (remove the ENA jumper on the board)
PITCH_PWM_FREQ = 1000  # Hz

# PITCH_DIRECTION: a positive command must move the barrel UP.
# If it moves down instead, set this to -1.
PITCH_DIRECTION = -1

# Vertical centering
PITCH_GAIN      = 100  # Motor effort (%) per radian of vertical error
PITCH_MIN_SPEED = 100   # Lowest effort that actually moves the motor
PITCH_MAX_SPEED = 100   # Cap on effort (same as min = constant speed while moving)
PITCH_MARGIN    = 0.08 # Radians from image center (vertical) that counts as "centered"
PITCH_BRAKE     = True  # True = brake when stopped (helps if the barrel sags), False = coast

# --- Position tracking (no encoder, no homing) -----------------------------
# The pitch motor does NOT move at startup. Position is estimated from motor run time,
# starting from wherever you place the barrel BEFORE launching the program.
# Position 0 = top, PITCH_TRAVEL_BUDGET = bottom (seconds of travel at PITCH_REF_SPEED).
# Only the BOTTOM is protected. There is no upward limit, so the barrel can always tilt up.
# Downward travel available at startup = (1 - PITCH_START_POSITION) x PITCH_TRAVEL_BUDGET.
PITCH_START_POSITION = 0.5 # Barrel position at startup: 0.0 = top, 0.5 = mid-travel, 1.0 = bottom
PITCH_RETURN_TO_START = True  # While searching, tilt the barrel back to the start position so the
                              # next balloon (maybe at a different height) comes into view
PITCH_REF_SPEED     = 100   # Effort (%) at which you measured the full-travel time
PITCH_TRAVEL_BUDGET = 0.7  # PLACEHOLDER: time a full top-to-bottom sweep at PITCH_REF_SPEED,
                           # then set this a bit LESS (e.g. 80%) so the software stops before
                           # the mechanical limit. Without switches this is your only protection.

# --- Optional bottom limit switch -------------------------------------------
USE_BOTTOM_SWITCH = False  # True if you wired a switch at the bottom of travel
PITCH_LIMIT_DOWN  = 21     # GPIO (BCM) for that switch, wired between the pin and ground
BOTTOM_SWITCH_NC  = False  # True for a normally-closed switch (a broken wire then reads as
                           # "pressed", so the motor stops instead of driving on)

# --- Backing up when the pitch can't reach the target ----------------------
# If the pitch motor is at its limit and the target is still above/below image center,
# the robot drives backward. Moving away shrinks the up/down angle to the target, so it
# drifts toward the image center. It keeps steering left/right while backing.
# NOTE: there are no rear sensors, so make sure the area behind the robot is clear.
BACKUP_ENABLED         = False
BACKUP_FOR_LOW_TARGETS  = True   # Target below center while the barrel is at its bottom limit
BACKUP_FOR_HIGH_TARGETS = True   # Target above center while the barrel is at its top limit
BACKUP_SPEED    = 0.3    # Reverse effort (same units as the forward effort in your tracking code)
BACKUP_MAX_TIME = 2.0    # Max total seconds of backing per balloon (including backing up to bring a
                       # lost low target back into view), then it accepts the best it can do

# ---------------------------------------------------------------------------
# Start path (driven ONCE at startup, before the search). See L3_path_drive.py
# Steps run in order: ("forward", meters), ("back", meters), ("right", degrees), ("left", degrees)
# ---------------------------------------------------------------------------
START_PATH_ENABLED = True
START_PATH = [("forward", 2.5), ("right",45),("forward",0.7)]
TURN_PATH = [("right", 45)]
PATH_SPEED        = 0.2  # m/s while driving the path (SCUTTLE max is about 0.4)
PATH_SLOW_SPEED   = 0.15  # m/s for the last PATH_SLOW_ZONE meters of each move (stops more accurately)
PATH_SLOW_ZONE    = 0.10  # meters
HEADING_GAIN      = 0.0   # How hard it steers to stay straight (rad/s per rad of heading error)
HEADING_MAX_CORRECTION = 0.5  # Cap on that steering (rad/s)
PATH_TURN_SPEED   = 0.8   # rad/s for path turns
PATH_TURN_MIN_SPEED = 0.5 # rad/s: slowest turn speed near the end (too low and the wheels stall)
PATH_TURN_GAIN    = 1.5   # Turn speed per rad of heading left to turn
PATH_TURN_TOLERANCE_DEG = 2.0  # A turn is done within this many degrees
PATH_DEBUG        = True  # Print x, y, heading while driving the path

# Encoder calibration. Check with:  python3 L3_path_drive.py odom  (push the robot by hand)
#   Push it exactly 1.00 m: if it says 0.95 m, set ODOM_DIST_SCALE = 1.00 / 0.95
#   Spin it exactly 360 deg: if it says 340 deg, set ODOM_TURN_SCALE = 360 / 340
ODOM_DIST_SCALE = 2.0
ODOM_TURN_SCALE = 1.0

# ---------------------------------------------------------------------------
# Obstacle (watched for by the camera only while driving forward on the start path)
# Same HSV format as TARGETS. Its color must NOT overlap RED, GREEN or YELLOW.
# ---------------------------------------------------------------------------
OBSTACLE_ENABLED = True
OBSTACLE = {
    "name": "OBSTACLE",
    "ranges": [((90, 120, 0), (130, 255, 255))],   # PLACEHOLDER (Target). Set to your object's color.
}
OBSTACLE_TRIGGER_AREA   = 1000  # PLACEHOLDER: blob area (pixels) when it's close enough to go around.
                                # It grows as the robot gets closer: watch the "obstacle seen: area"
                                # prints and use the area at the distance you want it to react.
OBSTACLE_PATH_ANGLE     = 0.35  # Only avoid it if it's within this angle (rad) of straight ahead
OBSTACLE_CONFIRM_FRAMES = 3     # Frames in a row before reacting (ignores one-frame glitches)
AVOID_SIDE        = "auto"      # "left", "right", or "auto" (go around on the side away from it)
AVOID_BACKUP_M    = 0.20        # Back up this far first
AVOID_SIDESTEP_M  = 0.40        # Then sideways this far (must clear the object's half-width + robot's)
# How far forward it drives before coming back to the path is worked out from these three:
OBSTACLE_TRIGGER_DISTANCE_M = 0.50  # PLACEHOLDER: distance from the robot's CENTER to the obstacle's
                                    # front face at the moment it reacts (measure it once)
OBSTACLE_DEPTH_M  = 0.30        # PLACEHOLDER: how deep the obstacle is (front to back, along the path)
AVOID_CLEARANCE_M = 0.30        # Extra distance past the obstacle before turning back in
                                # (about half the robot's length plus a margin)
AVOID_MAX_PER_LEG = 10000           # Max detours per path segment (stops endless loops)

# ---------------------------------------------------------------------------
# Firing rules
# ---------------------------------------------------------------------------
FIRE_COLORS    = ["RED"]  # Only these colors get shot. GREEN and YELLOW are announced but never fired at.
FIRE_HOLD_TIME = 4.0      # Seconds a RED balloon must stay centered (both axes, in a row) before firing (3-5)
AIM_TIMEOUT    = 20.0     # Max seconds spent trying to hold a RED balloon steady. If it never holds,
                          # the robot does NOT fire and moves on to the next balloon.

REPEAT_COLORS     = ["RED"]  # Colors that are never "done": after firing, the robot keeps searching for
                             # more of them. GREEN and YELLOW are only found once each.
AFTER_FIRE_IGNORE = 3.0      # Seconds red is ignored after a shot while the robot keeps turning, so it
                             # doesn't lock right back onto the balloon it just shot. Raise it if it
                             # re-targets the same balloon; lower it if red balloons are close together.

# ---------------------------------------------------------------------------
# Trigger servo (pinion gear driving a straight rack that pulls the trigger)
# Wiring: yellow (signal) -> pin 33 (GPIO 13), brown (ground) -> pin 34, red (+5V) -> 5V supply
# Find REST and FIRE first with:  python3 turret_trigger.py
# ---------------------------------------------------------------------------
TRIGGER_ENABLED      = True  # Set True once REST and FIRE angles are measured
TRIGGER_PIN          = 13     # GPIO (BCM) number = physical pin 33
TRIGGER_REST_ANGLE   = 180     # PLACEHOLDER: angle where the rack is pulled back (trigger released)
TRIGGER_FIRE_ANGLE   = 0    # PLACEHOLDER: angle where the rack has pulled the trigger
                              # Firing spins the servo COUNTERCLOCKWISE. On most hobby servos a
                              # LARGER angle = counterclockwise (looking at the gear), so FIRE > REST.
                              # If yours turns clockwise toward FIRE, make FIRE smaller than REST.
                              # Don't go past the end of the rack: the servo will stall and strain
TRIGGER_MOVE_TIME    = 0.5    # Seconds to let the servo travel between REST and FIRE
TRIGGER_HOLD_TIME    = 0.1    # Seconds to hold the trigger pulled
TRIGGER_SHOTS        = 1      # Shots per balloon
TRIGGER_BETWEEN_SHOTS = 0.5   # Seconds between shots (if TRIGGER_SHOTS > 1)
TRIGGER_RELAX        = True   # Stop the servo signal when idle (no buzzing or heat).
                              # Set False if the rack drifts forward on its own.
TRIGGER_MIN_PULSE_MS = 0.5    # Pulse width for 0 degrees (typical hobby servo: 0.5-1.0 ms)
TRIGGER_MAX_PULSE_MS = 2.5    # Pulse width for 180 degrees (typical: 2.0-2.5 ms)

# ---------------------------------------------------------------------------
# Camera
# ---------------------------------------------------------------------------
SIZE_W = 240           # Resized image width in pixels
SIZE_H = 160           # Resized image height in pixels
FOV    = 1             # Camera horizontal field of view in radians (estimate)
FOV_V  = 0.75          # Camera vertical field of view in radians (estimate)
LOOP_DELAY = 0.05      # Seconds between frames

# ---------------------------------------------------------------------------
# Debug printing
# ---------------------------------------------------------------------------
DEBUG_VISION = True    # Print what the camera sees every frame: each color's blob size and position
DEBUG_EVERY  = 1       # Print every Nth frame only (e.g. 3) if the output scrolls too fast