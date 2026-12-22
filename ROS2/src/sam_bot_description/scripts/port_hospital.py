import re, sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()

# 1. remove all spot lights
s = re.sub(r'\s*<light name=.*?</light>', '', s, flags=re.S)

# 2. drop heavy / decorative models (matched against the model name, lowercase).
#    People (opscrubs, elder*, *visitor*, patient*) are kept for the vision test.
DROP = ['ceiling', 'portrait', 'trash', 'carpet', 'tv_', 'coffeetable',
        'sofa', 'kitchencabinet', 'refrigerator', 'cluttering',
        'curtain', 'toilet', 'shower', 'kitchensink', 'drawer',
        'adjtable', 'bedtable', 'bedsidetable', 'visitorchair',
        'potatochipchair', 'whitechipchair', 'officechair',
        'instrumentcart', 'surgicaltrolley', 'anesthesia',
        'vendingmachine', 'metalcabinet', 'cgmclassic', 'mopcart',
        'parkingtrolley', 'storagerack']

def drop(m):
    block = m.group(0)
    uri = re.search(r'<uri>model://([^<]+)</uri>', block).group(1).lower()
    return '' if any(k in uri for k in DROP) else block

s = re.sub(r'\s*<model name="[^"]+">\s*<include>.*?</model>', drop, s, flags=re.S)

# 3. fix models placed at absurd heights
s = s.replace('-7.54989e+08', '0')

# 4. replace physics (bigger step = fewer iterations)
s = re.sub(r'<physics.*?</physics>',
           '<physics name="p" type="ignored"><max_step_size>0.005</max_step_size>'
           '<real_time_factor>1.0</real_time_factor></physics>', s, flags=re.S)

# 5. unwrap <model><include> wrappers into plain static <include> elements
s = re.sub(
    r'<model name="([^"]+)">\s*<include>\s*<uri>([^<]+)</uri>\s*</include>\s*<pose>([^<]*)</pose>\s*</model>',
    r'<include><name>\1</name><uri>\2</uri><pose>\3</pose><static>true</static></include>',
    s)

# 6. add Harmonic plugins, one light, no shadows
extra = '''
        <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
        <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
        <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
        <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
            <render_engine>ogre2</render_engine>
        </plugin>
        <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
        <scene><ambient>0.7 0.7 0.7 1</ambient><shadows>false</shadows></scene>
        <light type="directional" name="sun">
            <cast_shadows>false</cast_shadows>
            <pose>0 0 10 0 0 0</pose>
            <diffuse>0.9 0.9 0.9 1</diffuse>
            <direction>-0.2 0.1 -0.9</direction>
        </light>'''
s = s.replace('<world name="world">', '<world name="world">' + extra, 1)

# 7. rename the world (Harmonic reserves the name "world") and bump SDF version
s = s.replace('<world name="world">', '<world name="hospital_world">')
s = s.replace('<sdf version="1.6">', '<sdf version="1.8">')

open(dst, 'w').write(s)
print('wrote', dst)