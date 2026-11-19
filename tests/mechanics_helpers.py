"""Small physical URDF tree shared by mechanics tests; no external assets."""
from dataclasses import replace
from pathlib import Path

from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
from dexstation.model.spec import ArmSpec, HandSpec, TableSpec, WorkcellSpec


def physical_spec(directory):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    def inertial(mass):
        return f'<inertial><origin xyz=".02 .01 .03" rpy=".1 .2 .3"/><mass value="{mass}"/><inertia ixx=".002" iyy=".003" izz=".004" ixy=".0001" ixz=".0002" iyz=".0003"/></inertial>'
    arm = '<robot name="arm"><link name="base">'+inertial(1)+'</link>'
    for i in range(1,8):
        parent = 'base' if i==1 else 'link'+str(i-1)
        arm += f'<link name="link{i}">{inertial(1+i/10)}</link><joint name="j{i}" type="revolute"><parent link="{parent}"/><child link="link{i}"/><origin xyz=".1 0 .1" rpy=".1 .2 .3"/><axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="100" velocity="2"/></joint>'
    (directory/'arm.urdf').write_text(arm+'</robot>')
    hand = '<robot name="hand"><link name="hand_base_link">'+inertial(.1)+'</link>'
    for i,name in enumerate(G20_JOINT_NAMES):
        hand += f'<link name="finger{i}">{inertial(.01+i/1000)}</link><joint name="{name}" type="revolute"><parent link="hand_base_link"/><child link="finger{i}"/><origin xyz="{i/100} 0 .03"/><axis xyz="0 1 0"/><limit lower="-3" upper="3" effort="1" velocity="2"/></joint>'
    (directory/'hand.urdf').write_text(hand+'</robot>')
    a = ArmSpec(str(directory/'arm.urdf'),'base','link7',(0,0,1,1,0,0,0),tuple(i/20 for i in range(7)),tuple('j'+str(i) for i in range(1,8)))
    h = HandSpec(str(directory/'hand.urdf'),'hand_base_link',(0,0,.1,1,0,0,0),'unverified',tuple(i/40 for i in range(21)))
    return WorkcellSpec('physical','world',TableSpec((0,0,0,1,0,0,0),(.1,.1,.01)),a,h,(),right_arm=a,right_hand=h)
