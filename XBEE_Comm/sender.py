import time
import pygame
import serial

# --- CONFIGURATION ---
XBEE_PORT = "COM7"  # Change to your XBee's COM port (e.g., "COM4" or "/dev/ttyUSB0")
BAUD_RATE = 9600
SEND_RATE_HZ = 20  # Send 20 packets per second (prevents flooding the 9600 baud link)
DEADZONE = 0.1  # Ignore tiny stick drift below 10%


def apply_deadzone(val, deadzone=DEADZONE):
    return 0.0 if abs(val) < deadzone else val


def main():
    # 1. Connect to the XBee
    try:
        xbee = serial.Serial(XBEE_PORT, BAUD_RATE, timeout=1)
        print(f"Connected to XBee on {XBEE_PORT}")
    except serial.SerialException as e:
        print(f"Could not open {XBEE_PORT}: {e}")
        print("Make sure XCTU is closed so the port isn't locked.")
        return

    # 2. Initialize Pygame and the Xbox Controller
    pygame.init()
    pygame.joystick.init()

    if pygame.joystick.get_count() == 0:
        print("No controller detected! Plug in your Xbox controller and try again.")
        return

    controller = pygame.joystick.Joystick(0)
    controller.init()
    print(f"Controller connected: {controller.get_name()}")
    print("Streaming inputs... Press Ctrl+C to stop.\n")

    try:
        while True:
            # Pump pygame events to update controller state
            pygame.event.pump()

            # Read Left Stick X/Y and Right Stick X/Y (mapped to -100 to 100)
            lx = int(apply_deadzone(controller.get_axis(0)) * 100)
            ly = int(
                apply_deadzone(-controller.get_axis(1)) * 100
            )  # Inverted so Up is +100
            rx = int(apply_deadzone(controller.get_axis(2)) * 100)
            ry = int(apply_deadzone(-controller.get_axis(3)) * 100)

            # Read Face Buttons (A=0, B=1, X=2, Y=3)
            btn_a = controller.get_button(0)
            btn_b = controller.get_button(1)
            btn_x = controller.get_button(2)
            btn_y = controller.get_button(3)

            # Format a compact, easy-to-parse packet ending with a newline
            # Format: <LX,LY,RX,RY,A,B,X,Y>\n
            packet = f"<{lx},{ly},{rx},{ry},{btn_a},{btn_b},{btn_x},{btn_y}>\n"

            # Send over XBee
            xbee.write(packet.encode("utf-8"))
            print(f"Sent: {packet.strip()}", end="\r")

            time.sleep(1.0 / SEND_RATE_HZ)

    except KeyboardInterrupt:
        print("\nStopping stream...")
    finally:
        # Send a neutral zero packet on exit so motors/servos stop safely
        xbee.write(b"<0,0,0,0,0,0,0,0>\n")
        xbee.close()
        pygame.quit()


if __name__ == "__main__":
    main()