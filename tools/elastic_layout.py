"""Generate or validate the 8817 Elastic 2026 layout with the Python standard library."""
import json
import sys
from pathlib import Path

layout = dict(version=1.0, grid_size=40, tabs=[])
path = Path('src/main/deploy/elastic-layout.json')
def tab(name):
    global cards, cells
    cards, cells = [], set()
    layout['tabs'].append(dict(name=name, grid_layout=dict(layouts=[], containers=cards)))

def card(x,y,w,h,title,key,kind='Large Text Display',**props):
    for u in range(x,x+w):
        for v in range(y,y+h):
            assert (u,v) not in cells and 0 <= u < 30 and 0 <= v < 12, title
            cells.add((u,v))
    props.update(topic='/SmartDashboard/'+key,period=.1)
    if kind=='Boolean Box':
        props.update(true_color=0xff008269, false_color=0xffa33445,true_icon='Checkmark',false_icon='X')
        if key in ['8817/Brownout','Hub/Jammed','Match/Warning','Review/Recovery']:
            props.update(true_color=0xffbe3d30,false_color=0xff273851,true_icon='Exclamation Point',false_icon='None')
    cards.append(dict(title=title,x=x*40.0,y=y*40.0,width=w*40.0,height=h*40.0,type=kind,properties=props))

def row(y,*items,x=0,h=3):
    for label in items:
        title,key,*width = label.split('|')
        w = int(width[0]) if width else 5
        kind = 'Large Text Display'
        if key.startswith('!'):
            kind,key = 'Boolean Box',key[1:]
        card(x,y,w,h,title,key,kind)
        x += w

def chooser(x,y,w):
    card(x,y,w,3,'Autonomous routine','Auto Choices','ComboBox Chooser')
def field(x,y,w,h):
    card(x,y,w,h,'Estimated field position','8817/Field','Field',field_game='Rebuilt',robot_width=.9525,robot_length=.8255)
def bar(x,y,w,title,key,maximum):
    card(x,y,w,3,title,key,'Number Bar',min_value=0.0,max_value=float(maximum),orientation='horizontal',divisions=5)

tab('Drive')
row(0,'Phase|Match/Phase|7','Left · s|Match/Seconds|4','Hub active|!Match/OurHubActive','Shift in · s|Match/NextChange','Warning|!Match/Warning|4','Battery · V|8817/Voltage')
field(0,3,15,9)
row(3,'Fuel / 50|Hub/Hopper','Scored|Hub/Scored','Assist ready|!Hub/Ready',x=15)
row(6,'Fresh pose|!8817/Fresh','Aligned|!Hub/Aligned','Jam|!Hub/Jammed',x=15)
row(9,'Driver cue · SIM|Hub/Cue|10','Auto intake|!Hub/AutoIntake',x=15)

tab('Robot')
field(0,0,15,9)
row(0,'Mode|Match/Phase','DS time · s|Match/Seconds','Alliance|8817/Alliance',x=15)
row(3,'Battery · V|8817/Voltage','CAN · %|8817/CAN','Gyro|!8817/Gyro',x=15)
row(6,'Speed · m/s|8817/Speed','Yaw · deg|8817/Yaw','Source|8817/Source',x=15)
row(9,'Inspect|8817/Inspect|20','DS|!8817/DS','Pad|!8817/Pad')

tab('Auto')
chooser(0,0,15)
row(0,'Cycle|Cycle/Phase|10','Alliance|8817/Alliance',x=15)
field(0,3,15,6)
card(0,9,5,3,'SIM opponent','Practice/Opponent','Toggle Switch')
row(9,'Taken|Practice/Taken','Contacts|Practice/Contacts',x=5)
row(3,'First pickup|Cycle/FirstSwipe','Second pickup|Cycle/Neutral','Scored|Cycle/Scored',x=15)
row(6,'Run · s|Cycle/Seconds','Overtime · s|Cycle/Overtime','Low · V|Cycle/MinimumVolts',x=15)
row(9,'Leg 2 start · s|Cycle/SecondStart','Peak · m/s|Cycle/PeakSpeedMps','At 20 s|Cycle/At20',x=15)

tab('Preflight')
chooser(0,0,15)
row(0,'Source|8817/Source','Alliance|8817/Alliance','Checks|!8817/Checks',x=15)
row(3,'Inspect before enabling|8817/Inspect|20','Enabled|!8817/Enabled','FMS|!8817/FMS')
row(6,'Driver Station|!8817/DS','Controller 0|!8817/Pad','Gyro|!8817/Gyro','Fresh pose|!8817/Fresh','Battery · V|8817/Voltage','Brownout|!8817/Brownout')
row(9,'Cameras|8817/Cameras','Front left|!8817/Camera0','Rear right|!8817/Camera1','Tags · FL|8817/Tags0','Tags · RR|8817/Tags1','Pose age · ms|8817/AgeMs')

tab('Scoring')
row(0,'Target range · m|Hub/DistanceMeters','Aim error · deg|Hub/Error','Hood · deg|Hub/HoodDegrees','Exit · m/s|Hub/SimSpeedMps','Aligned|!Hub/Aligned','Assist ready|!Hub/Ready')
bar(0,3,15,'Drum speed · %','Power/DrumPercent',100)
bar(15,3,15,'Hopper · fuel','Hub/Hopper',50)
row(6,'Fired|Hub/Shots','Scored|Hub/Scored','Missed|Hub/Missed','Inactive|Match/InactiveFuel','Accuracy · %|Hub/Accuracy','Full|!Hub/Full')
row(9,'Mode|Hub/Intake','Pivot · deg|Hub/Pivot','Roller · rad/s|Hub/RollerSpeed','Roller · A|Hub/RollerAmps','Jam|!Hub/Jammed','Auto intake|!Hub/AutoIntake')

tab('Swerve')
for i,corner in enumerate(['FL','FR','BL','BR']):
    row(i*3,*[f'{corner} {name}|{flag}8817/{corner}/{key}|{w}' for name,key,flag,w in [
        ('drive','Drive','!',4),('steer','Steer','!',4),('encoder','Encoder','!',4),('deg','Angle','',5),
        ('m/s','Speed','',5),('drive A','DriveA','',4),('steer A','SteerA','',4)]])

tab('Power + CAN')
row(0,'Source|8817/Source','Bus · V|8817/Voltage','Brownout|!8817/Brownout','SIM total · A|Power/TotalAmps','SIM mech · A|Power/MechanismAmps','Auto low · V|Cycle/MinimumVolts')
card(0,3,15,6,'Battery history · V','8817/Voltage','Graph')
card(15,3,15,6,'roboRIO CAN utilization · %','8817/CAN','Graph')
row(9,'Bus off|8817/BusOff','TX full|8817/TxFull','TX errors|8817/TxErrors','RX errors|8817/RxErrors','CAN · %|8817/CAN','Gyro|!8817/Gyro')

tab('Vision + nav')
field(0,0,15,12)
row(0,'Fresh pose|!8817/Fresh','Pose age · ms|8817/AgeMs','Cameras|8817/Cameras',x=15)
row(3,'Front left|!8817/Camera0','Rear right|!8817/Camera1','Speed · m/s|8817/Speed',x=15)
row(6,'FL tags|8817/Tags0','RR tags|8817/Tags1','Yaw · deg|8817/Yaw',x=15)
row(9,'Navigation|Navigation/Status|10','Aim · deg|Hub/Error',x=15)


tab('Review')
row(0,'Last local match|Review/Status|10','Score at 20 s|Review/At20','Practice auto|Match/AutoPoints','Total|Review/Scored','Fired|Review/Shots')
row(3,'Scored · %|Review/Accuracy','Inactive|Review/Inactive','Lowest · V|Review/MinV','Peak · A|Review/PeakA','Travel · m|Review/Distance','Overtime · s|Review/Overtime')
row(6,'Last auto|Review/Auto|15','Runs|Review/Runs','Two scores|Review/Both','50+ at 20 s|Review/Hit50')
row(9,'Last auto outcome|Review/Result|10','At 20 s|Cycle/At20','Mean at 20 s|Review/Mean','Time · s|Cycle/Seconds','Min · V|Cycle/MinimumVolts')
tab('Auto stats')
row(0,'Routine · last attempt|Review/Auto|15','Outcome|Review/Result|10','Runs|Review/Runs')
row(3,'Mean at 20 s|Review/Mean','Best at 20 s|Review/Best','50+ by 20|Review/Hit50','60+ by 20|Review/Hit60','Two scores|Review/Both','On time|Review/OnTime')
row(6,'Last · fuel at 20 s|Review/Last20','Final fuel|Review/Final','Extra fuel|Review/Extra','Time · s|Review/Duration','Overtime · s|Review/ExtraTime','Recovery|!Review/Recovery')
row(9,'First pickup|Review/First','Second pickup|Review/Second','Lowest · V|Review/Low','Peak · m/s|Review/Peak','50+ and on time|Review/Target|10')

data=json.dumps(layout,indent=2,ensure_ascii=False)+'\n'
if '--check' in sys.argv:
    assert path.read_text(encoding='utf-8') == data
else:
    path.write_text(data,encoding='utf-8')
print(len(layout['tabs']), 'tabs,',sum(len(t['grid_layout']['containers']) for t in layout['tabs']),'widgets')
