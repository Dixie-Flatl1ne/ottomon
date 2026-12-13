# Ottomon virtual test report

97 of 97 checks pass. Run time 67 s.


## mesh

| check | result | measured |
|---|---|---|
| body_tub.stl | pass | watertight=True bodies=1 vol=38.24 cm3 size=84.0x79.8x30.9 mm |
| body_dome.stl | pass | watertight=True bodies=1 vol=19.78 cm3 size=83.7x79.0x57.0 mm |
| leg_left.stl | pass | watertight=True bodies=1 vol=2.63 cm3 size=26.7x26.1x22.8 mm |
| leg_right.stl | pass | watertight=True bodies=1 vol=2.63 cm3 size=26.7x26.1x22.8 mm |
| foot_left.stl | pass | watertight=True bodies=1 vol=11.75 cm3 size=39.0x51.7x17.3 mm |
| foot_right.stl | pass | watertight=True bodies=1 vol=11.75 cm3 size=39.0x51.7x17.3 mm |
| ear_left.stl | pass | watertight=True bodies=1 vol=1.34 cm3 size=16.0x38.7x4.0 mm |
| ear_right.stl | pass | watertight=True bodies=1 vol=1.34 cm3 size=16.0x38.7x4.0 mm |
| tail.stl | pass | watertight=True bodies=1 vol=1.17 cm3 size=15.3x24.3x5.0 mm |
| eye_inlay.stl | pass | watertight=True bodies=1 vol=0.08 cm3 size=11.7x16.5x0.6 mm |
| fit_coupon.stl | pass | watertight=True bodies=1 vol=6.43 cm3 size=74.0x22.0x6.0 mm |
| carrier_xiao_esp32s3.stl | pass | watertight=True bodies=1 vol=0.93 cm3 size=29.0x24.0x4.0 mm |
| carrier_esp32s3_zero.stl | pass | watertight=True bodies=1 vol=1.01 cm3 size=29.0x26.5x4.0 mm |

## hip servo

| check | result | measured |
|---|---|---|
| nominal 22.8x12.2, side L | pass | seated overlap 0.000 mm3, worst overlap while lowering in 0.000 mm3, tab seat area 102 mm2 |
| nominal 22.8x12.2, side R | pass | seated overlap 0.000 mm3, worst overlap while lowering in 0.000 mm3, tab seat area 102 mm2 |
| largest 23.1x12.6, side L | pass | seated overlap 0.000 mm3, worst overlap while lowering in 0.000 mm3, tab seat area 109 mm2 |
| largest 23.1x12.6, side R | pass | seated overlap 0.000 mm3, worst overlap while lowering in 0.000 mm3, tab seat area 109 mm2 |
| smallest 22.2x11.8, side L | pass | seated overlap 0.000 mm3, worst overlap while lowering in 0.000 mm3, tab seat area 92 mm2 |
| smallest 22.2x11.8, side R | pass | seated overlap 0.000 mm3, worst overlap while lowering in 0.000 mm3, tab seat area 92 mm2 |
| gear boss stays inside the floor | pass | boss face 0.40 mm above the floor underside |

## foot servo

| check | result | measured |
|---|---|---|
| nominal 22.8x12.2, side L | pass | seated overlap 0.000 mm3, worst overlap while sliding in 0.000 mm3, tab seat area 102 mm2 |
| largest 23.1x12.6, side L | pass | seated overlap 0.000 mm3, worst overlap while sliding in 0.000 mm3, tab seat area 109 mm2 |
| smallest 22.2x11.8, side L | pass | seated overlap 0.000 mm3, worst overlap while sliding in 0.000 mm3, tab seat area 92 mm2 |
| cable leaves through the window, side L | pass | overlap with cable 0.000 mm3 |
| nominal 22.8x12.2, side R | pass | seated overlap 0.000 mm3, worst overlap while sliding in 0.000 mm3, tab seat area 102 mm2 |
| largest 23.1x12.6, side R | pass | seated overlap 0.000 mm3, worst overlap while sliding in 0.000 mm3, tab seat area 109 mm2 |
| smallest 22.2x11.8, side R | pass | seated overlap 0.000 mm3, worst overlap while sliding in 0.000 mm3, tab seat area 92 mm2 |
| cable leaves through the window, side R | pass | overlap with cable 0.000 mm3 |
| tunnel roof and floor thickness | pass | roof 1.7 mm, floor 2.4 mm, bridge span 23.6 mm |

## horn sockets

| check | result | measured |
|---|---|---|
| hip horn seats in the leg, side L | pass | overlap 0.000 mm3, free rotation in the channel +/-1.24 deg |
| ankle horn seats in the leg, side L | pass | overlap 0.000 mm3, free rotation in the channel +/-1.24 deg |
| hip horn seats in the leg, side R | pass | overlap 0.000 mm3, free rotation in the channel +/-1.24 deg |
| ankle horn seats in the leg, side R | pass | overlap 0.000 mm3, free rotation in the channel +/-1.24 deg |
| leg cannot fall off or bind on the hip horn | pass | vertical play between 0.3 and 1.6 mm over hub lengths 2.4-3.4 mm |
| ankle horn reaches the spline | pass | spline engagement 3.1 of 3.2 mm |

## leg under body

| check | result | measured |
|---|---|---|
| running gap to the body floor, side L | pass | overlap 0.000 mm3, gap 0.30 mm |
| hip shaft passes through the leg, side L | pass | overlap 0.000 mm3 |
| foot slides onto the ankle horn, side L | pass | worst overlap on the way in 0.000 mm3, servo-to-strut gap 0.90 mm |
| running gap to the body floor, side R | pass | overlap 0.000 mm3, gap 0.30 mm |
| hip shaft passes through the leg, side R | pass | overlap 0.000 mm3 |
| foot slides onto the ankle horn, side R | pass | worst overlap on the way in 0.000 mm3, servo-to-strut gap 0.90 mm |

## dome

| check | result | measured |
|---|---|---|
| seats on the tub | pass | overlap 0.000 mm3 |
| slides over the lip; only the 4 detents snap | pass | lip overlap 0.000 mm3, detent interference up to 0.10 mm3 (0.35 mm proud) |
| lip clearance | pass | no contact when shifted 0.12 mm sideways (overlap 0.000 mm3) |
| clears hip servo L | pass | gap 9.3 mm |
| clears hip servo R | pass | gap 9.3 mm |

## electronics

| check | result | measured |
|---|---|---|
| xiao_esp32s3: carrier and board fit | pass | overlaps 0.000 mm3, drop-in overlap 0.000 mm3, carrier-to-dome gap 0.88 mm |
| xiao_esp32s3: board 0.2 mm oversize still drops in | pass | overlap 0.000 mm3 |
| xiao_esp32s3: USB-C plug (12.5 x 6.8 mm overmould) reaches the socket | pass | overlap 0.000 mm3, plug stops 0.3 mm from the socket face |
| esp32s3_zero: carrier and board fit | pass | overlaps 0.000 mm3, drop-in overlap 0.000 mm3, carrier-to-dome gap 0.85 mm |
| esp32s3_zero: board 0.2 mm oversize still drops in | pass | overlap 0.000 mm3 |
| esp32s3_zero: USB-C plug (12.5 x 6.8 mm overmould) reaches the socket | pass | overlap 0.000 mm3, plug stops 0.3 mm from the socket face |
| carrier is keyed to the deck | pass | blocked after 0.6 mm fore-aft (1.94 mm3) and 0.5 mm sideways (7.95 mm3) |
| battery bay takes a 25 x 35 x 10 mm LiPo | pass | overlap 0.000 mm3, bay 25.3 wide, 20.9 high |
| battery slides in under the deck | pass | worst overlap 0.000 mm3 over 38 positions, tilting over the bay's front edge |

## trim

| check | result | measured |
|---|---|---|
| ear L plugs into its slot | pass | worst overlap on the way in 0.000 mm3 |
| ear R plugs into its slot | pass | worst overlap on the way in 0.000 mm3 |
| tail plugs into its slot | pass | worst overlap 0.000 mm3 |
| eye inlay L drops into its pocket | pass | 0.000 mm3 outside the pocket outline, edge gap under 0.4 mm |
| eye inlay R drops into its pocket | pass | 0.000 mm3 outside the pocket outline, edge gap under 0.4 mm |
| wall left behind the eye pockets | pass | 1.2 mm |

## assembly

| check | result | measured |
|---|---|---|
| no two of the 19 parts overlap in the neutral pose | pass | worst overlap 0.000 mm3  |

## motion

| check | result | measured |
|---|---|---|
| ankle roll to +/-27.5 deg: foot never touches its own leg | pass | clear |
| hip +/-30 deg x ankle +/-25 deg: leg and foot stay clear of the body | pass | closest approach 1.1 mm at hip -30, ankle 25 deg |
| left and right legs never touch anywhere inside the firmware's limits | pass | 7480 allowed hip/ankle combinations swept; collisions: 0 ; closest approach over 1 mm |
| limits are not looser than needed | pass | 2 of 3 poses just outside the limits collide |

## balance

| check | result | measured |
|---|---|---|
| standing, with battery | pass | mass 156 g, centre of mass x=-0.0 y=-1.2 z=36.3 mm, 25.2 mm inside the footprint, tips at 35 deg |
| standing, USB powered, no battery | pass | mass 141 g, centre of mass x=-0.0 y=-1.9 z=36.6 mm, 25.8 mm inside the footprint, tips at 35 deg |
| on one foot, ankles at 15 deg | pass | centre of mass 3.6 mm inside the stance sole, other foot 10.9 mm off the ground |
| on one foot, ankles at 20 deg | pass | centre of mass 6.5 mm inside the stance sole, other foot 14.4 mm off the ground |
| on one foot, ankles at 25 deg | pass | centre of mass 9.5 mm inside the stance sole, other foot 17.7 mm off the ground |
| on one foot, ankles at 30 deg | pass | centre of mass 12.5 mm inside the stance sole, other foot 21.0 mm off the ground |
| on one foot at 25 deg without a battery | pass | 9.6 mm inside the stance sole |

## walk

| check | result | measured |
|---|---|---|
| one full stride, hips +/-25 deg, ankles +/-22 deg: no part touches another | pass | 0 collisions in 24 samples |
| weight stays over the stance foot while the other is lifted | pass | centre of mass at least 4.6 mm inside the stance sole; swing foot at least 10.7 mm up |
| each stride carries the robot forward | pass | 35.5 mm per stride (sideways drift 0.0 mm over two strides) |
| ankle servo has the torque to lean the robot | pass | needs about 32 N mm, an SG90 gives about 160 N mm at 4.8 V |

## print

| check | result | measured |
|---|---|---|
| body_tub | pass | bed contact 2553 mm2; flat ceilings: 5, longest bridge 11.5 mm, unsupported ledges: 0; widest sloped overhang beyond 52 deg: 0.0 mm |
| body_dome | pass | bed contact 463 mm2; flat ceilings: 0, longest bridge 0.0 mm, unsupported ledges: 0; widest sloped overhang beyond 52 deg: 0.0 mm |
| leg_left | pass | bed contact 497 mm2; flat ceilings: 1, longest bridge 1.8 mm, unsupported ledges: 0; widest sloped overhang beyond 52 deg: 0.0 mm |
| leg_right | pass | bed contact 497 mm2; flat ceilings: 1, longest bridge 1.8 mm, unsupported ledges: 0; widest sloped overhang beyond 52 deg: 0.0 mm |
| foot_left | pass | bed contact 1952 mm2; flat ceilings: 1, longest bridge 23.6 mm, unsupported ledges: 0; widest sloped overhang beyond 52 deg: 1.1 mm |
| foot_right | pass | bed contact 1952 mm2; flat ceilings: 1, longest bridge 23.6 mm, unsupported ledges: 0; widest sloped overhang beyond 52 deg: 1.1 mm |
| ear_left | pass | bed contact 385 mm2; flat ceilings: 0, longest bridge 0.0 mm, unsupported ledges: 0; widest sloped overhang beyond 52 deg: 0.0 mm |
| ear_right | pass | bed contact 385 mm2; flat ceilings: 0, longest bridge 0.0 mm, unsupported ledges: 0; widest sloped overhang beyond 52 deg: 0.0 mm |
| tail | pass | bed contact 244 mm2; flat ceilings: 0, longest bridge 0.0 mm, unsupported ledges: 0; widest sloped overhang beyond 52 deg: 0.0 mm |
| eye_inlay | pass | bed contact 142 mm2; flat ceilings: 0, longest bridge 0.0 mm, unsupported ledges: 0; widest sloped overhang beyond 52 deg: 0.0 mm |
| fit_coupon | pass | bed contact 1277 mm2; flat ceilings: 0, longest bridge 0.0 mm, unsupported ledges: 0; widest sloped overhang beyond 52 deg: 0.0 mm |
| carrier_xiao_esp32s3 | pass | bed contact 502 mm2; flat ceilings: 0, longest bridge 0.0 mm, unsupported ledges: 0; widest sloped overhang beyond 52 deg: 0.0 mm |
| carrier_esp32s3_zero | pass | bed contact 550 mm2; flat ceilings: 0, longest bridge 0.0 mm, unsupported ledges: 0; widest sloped overhang beyond 52 deg: 0.0 mm |

## slicer

| check | result | measured |
|---|---|---|
| the record is for the current STL files | pass | 13 files match |
| every part slices without errors | pass | 13 parts, 97 g and 9.3 h in total (one copy of each) |
| no part needs support material | pass | automatic supports (anything flatter than 40 deg) add 0.0 g to every part |
| slicer warnings | pass | only the known one: each foot has a 23 mm bridge over the servo tunnel, which has 0.3 mm of headroom to sag into |

## firmware

| check | result | measured |
|---|---|---|
| limiter holds for 200,000 random poses | pass | 0 poses escaped the limits |
| every pose of all 8 moves is collision-free | pass | 384 poses sampled from the firmware (203 distinct), collisions: 0 , outside the limits: 0, legs never closer than 3.0 mm |
| builds for both boards | pass | xiao_esp32s3: flash 30%, RAM 15%; esp32s3_zero: flash 77%, RAM 15% (Espressif 32 (9.0.0)) |
