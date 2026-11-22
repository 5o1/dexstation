"""Canonical SDL3 layout, task zones, and false-press groups."""
CHANNELS = ('left_x','left_y','right_x','right_y','left_trigger','right_trigger',
            'south','east','west','north','back','guide','start','left_stick',
            'right_stick','left_shoulder','right_shoulder','dpad_up','dpad_down',
            'dpad_left','dpad_right','misc1','right_paddle1','left_paddle1',
            'right_paddle2','left_paddle2','touchpad','misc2','misc3','misc4','misc5','misc6')
INDICES = {'ls':(0,1),'rs':(2,3),'lt':(4,),'rt':(5,),'a':(6,),'b':(7,),'x':(8,),
           'y':(9,),'view':(10,),'guide':(11,),'menu':(12,),'l3':(13,),'r3':(14,),
           'lb':(15,),'rb':(16,),'dpad_up':(17,),'dpad_down':(18,),
           'dpad_left':(19,),'dpad_right':(20,),'share':(21,)}
for i in range(22,32): INDICES[CHANNELS[i]]=(i,)
CONTROLS = tuple(c for c in INDICES if c not in CHANNELS[22:])
ZONES = {**dict.fromkeys(('a','b','x','y'),'face'),
         **dict.fromkeys(('dpad_up','dpad_down','dpad_left','dpad_right'),'dpad'),
         'ls':'left_stick','l3':'left_stick','rs':'right_stick','r3':'right_stick',
         'lb':'left_bumper','rb':'right_bumper','lt':'left_trigger','rt':'right_trigger',
         **dict.fromkeys(('view','menu','guide','share'),'center')}
FALSE_GROUPS = (('a','b','x','y'),('dpad_up','dpad_down','dpad_left','dpad_right'),
                ('ls','l3'),('rs','r3'),('lb','lt'),('rb','rt'),('view','menu','guide','share'))
FALSE_GROUP = {c:i for i,g in enumerate(FALSE_GROUPS) for c in g}
for c in CHANNELS[22:]: FALSE_GROUP[c]=c
DIRECTIONS = ('right','up_right','up','up_left','left','down_left','down','down_right')


def combo_tags(controls):
    c=set(controls)
    if len(c)<2: return ['atomic']
    tags=[]
    if c <= {'a','b','x','y'}: tags.append('same_zone_abxy')
    if c in ({'lb','lt'},{'rb','rt'}): tags.append('same_side_adjacent_zones')
    if len({ZONES[x] for x in c})==1 or c in ({'ls','l3'},{'rs','r3'}):
        tags.append('same_zone_simultaneous')
        if not c <= {'a','b','x','y'}: tags.append('other_same_zone')
        if c in ({'ls','l3'},{'rs','r3'}): tags.append('stick_tilt_click')
    left={'dpad_up','dpad_down','dpad_left','dpad_right','ls','l3','lb','lt'}
    right={'a','b','x','y','rs','r3','rb','rt'}
    if (c<=left or c<=right) and len({ZONES[x] for x in c})>1:
        tags.extend(['other_same_side_cross_zone','cross_zone_same_hand'])
    if c&left and c&right: tags.append('cross_hand')
    if any(ZONES[x]=='center' for x in c): tags.append('center_mixed')
    return tags
