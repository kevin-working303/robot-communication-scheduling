"""Central reservations for the synthetic mission. No radio or motion commands."""
class FleetAllocator:
    def assign(self, floor, positions, available, radius):
        # Stable robot order breaks ties. Local navigation may still pause an assignment.
        awards={}
        for i in sorted(available):
            candidates=[z for z in floor.cans if z['owner'] is None and z['lane']==floor.lane[i]
                        and 0<=(z['x']-positions[i,0])*floor.sign[i]<=radius]
            if candidates:
                target=min(candidates,key=lambda z:abs(z['x']-positions[i,0]))
                target['owner']=i
                awards[i]=target
        return awards
