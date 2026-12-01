import pcbnew, math

board = pcbnew.GetBoard()

for n in range(1, 48):
    mk = board.FindFootprintByReference(f"MK{n}")
    cap = board.FindFootprintByReference(f"C{n}")
    
    if mk and cap:
        pos = mk.GetPosition()
        # Convert orientation degrees to radians safely
        angle_deg = mk.GetOrientationDegrees()
        angle_rad = math.radians(angle_deg)
        
        # Place capacitor on Back copper layer (B.Cu)
        cap.SetLayer(pcbnew.B_Cu)
        
        # Offset 3.5mm perpendicular to the mic orientation
        dx = pcbnew.FromMM(3.5 * math.cos(angle_rad + math.pi/2))
        dy = pcbnew.FromMM(3.5 * math.sin(angle_rad + math.pi/2))
        
        cap.SetPosition(pcbnew.VECTOR2I(pos.x + int(dx), pos.y + int(dy)))
        cap.SetOrientationDegrees(angle_deg)

pcbnew.Refresh()