import pcbnew
import math

board = pcbnew.GetBoard()

# Acoustic Camera Configuration
N = 47                  # Number of microphones
c = 25.0                # Scaling factor in mm (max radius ~171 mm)
golden_angle = 137.50776 * (math.pi / 180.0)

for n in range(1, N + 1):
    r = c * math.sqrt(n)
    theta = n * golden_angle
    
    x = r * math.cos(theta)
    y = r * math.sin(theta)
    
    footprint = board.FindFootprintByReference(f"MK{n}")
    if footprint:
        # Move footprint relative to board origin (0,0)
        footprint.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y)))
        # Tangential rotation for routing
        footprint.SetOrientationDegrees(math.degrees(theta))

pcbnew.Refresh()