import sys
import numpy as np
sys.path.append('zmqRemoteApi')
import math
import time
from zmqRemoteApi import RemoteAPIClient
import random
import networkx as nx
import copy

#read me !!!
#for this assinment I have gotten RRT to work I just couldn't work out 
#how to set up the scene in compealia witht the shapes you wanted and 
# how to make them unmoveable.

#as for the interpulation I think I got it to give me the coeffecents 
# for the polonomial to work beause whenever I try to get it for a 
# function that intercepts the the x axis at 0 it gives me the proper as
# (i ran test against a video i followed for the math heres the URL https://www.youtube.com/watch?v=S7QIU0i1qLE)
# but when I do it with my path it gives the wrong answer


print ('Program started')
# connect to the coppelia scene
client = RemoteAPIClient()
if client != -1:
    print ('Connected to remote API server')
else:
    print ('Failed connecting to remote API server')
    sys.exit('Could not connect to Coppelia')


sim = client.getObject('sim')
# get the handles of arm joints
arm_handle = sim.getObject('/UR5')
armjoint1_handle = sim.getObject('/UR5/joint')
armjoint2_handle = sim.getObject('/UR5/joint/joint')
armjoint3_handle = sim.getObject('/UR5/joint/joint/joint')
armjoint4_handle = sim.getObject('/UR5/joint/joint/joint/joint')
armjoint5_handle = sim.getObject('/UR5/joint/joint/joint/joint/joint')
armjoint6_handle = sim.getObject('/UR5/joint/joint/joint/joint/joint/joint')
# get the handles of end effector
endeffector_handle = sim.getObject('/UR5/joint/joint/joint/joint/joint/joint/suctionPad')
# get the handles of the tables and boxes
# table1_handle = sim.getObject('/Table1')
# table2_handle = sim.getObject('/Table2')
# box1_handle = sim.getObject('/Box1')
# box2_handle = sim.getObject('/Box2')

# set the arm to position control
sim.setObjectInt32Param(armjoint1_handle, 2000, 1)
sim.setObjectInt32Param(armjoint1_handle, 2001, 1)
sim.setObjectInt32Param(armjoint2_handle, 2000, 1)
sim.setObjectInt32Param(armjoint2_handle, 2001, 1)
sim.setObjectInt32Param(armjoint3_handle, 2000, 1)
sim.setObjectInt32Param(armjoint3_handle, 2001, 1)
sim.setObjectInt32Param(armjoint4_handle, 2000, 1)
sim.setObjectInt32Param(armjoint4_handle, 2001, 1)
sim.setObjectInt32Param(armjoint5_handle, 2000, 1)
sim.setObjectInt32Param(armjoint5_handle, 2001, 1)
sim.setObjectInt32Param(armjoint6_handle, 2000, 1)
sim.setObjectInt32Param(armjoint6_handle, 2001, 1)

# function to control the movement of the arm, the input are the angles of joint1, joint2, joint3, joint4, joint5, joint6. The unit are in degrees
def move_arm(armpose):
    armpose_convert = []
    for i in range(6):
        armpose_convert.append(round(armpose[i]/180 * math.pi,3))
    sim.setJointTargetPosition(armjoint1_handle, armpose_convert[0])
    sim.setJointTargetPosition(armjoint2_handle, armpose_convert[1])
    sim.setJointTargetPosition(armjoint3_handle, armpose_convert[2])
    sim.setJointTargetPosition(armjoint4_handle, armpose_convert[3])
    sim.setJointTargetPosition(armjoint5_handle, armpose_convert[4]) 
    sim.setJointTargetPosition(armjoint6_handle, armpose_convert[5])    
    time.sleep(3)

# function to check the collision between each pf the components
def check_collision():
    robotCollection=sim.createCollection(0)
    sim.addItemToCollection(robotCollection, sim.handle_tree, arm_handle, 0)
    result = sim.checkCollision(robotCollection, sim.handle_all)[0]
    if result == 0:       
        return 0
    else:
        print('Collision detected!')
        return 1

def randompose_gen():
    return [math.floor(360*random.random()),math.floor(360*random.random()),math.floor(360*random.random()),math.floor(360*random.random()),math.floor(360*random.random()),math.floor(360*random.random())]

def detect_colision(pose):
    move_arm(pose)
    return check_collision()
def find_dist(start,end):
    y=0
    for x in range(len(start)):
        y=y+(start[x]-end[x])**2
    
    return math.sqrt(y)
def addposition(end_point,start_point,mag):
    dir_vec=[]
    for x in range(len (end_point)):
        dir_vec.append(end_point[x]-start_point[x])

    dir_vec=normaliz(dir_vec)
    for y in range(len(dir_vec)):
        dir_vec[y]=dir_vec[y]*mag

    return addvec(start_point,dir_vec)
    
        
    return vector
def addvec(vec1,vec2):
    vec=[]
    for x in range(len(vec1)):
        vec.append(vec1[x]+vec2[x])

    return vec
def find_mag(vector):
    y=0
    for x in vector:
        y=y+x**2
    
    return math.sqrt(y)
def normaliz(vec):
    mag=find_mag(vec)
    if mag==0:
        return vec
    normal=[]
    for x in range(len(vec)):
        normal.append(vec[x]/mag)

    return normal

def test(premess,data):
    print(premess)
    print(data)
    print()
def get_RRT(goal,start,DIST,explore):
    g=nx.Graph()

    if detect_colision(goal)or detect_colision(start):
        print("error start or goal not reachable")
        return 


    g.add_node(0,position=start)
    goal_not_found=True
    lastmade=0    
    while goal_not_found:
        # the flowing initalizes where the point will be at
        point_gen_choice=random.random()

        point=[0,0,0,0,0,0]
        if point_gen_choice<=explore:
            point=randompose_gen()
        else:
            point=goal


        close_node=0

        for curr_node in g.nodes:
#this find the colsest node in the and stores the index for it in close_node
            
            if find_dist(g.nodes[curr_node]["position"], point) < find_dist(g.nodes[close_node]["position"], point):
                close_node = curr_node


#this see if it has a collison
        consid_point=addposition(point,g.nodes[close_node]["position"],DIST)

        if not detect_colision(consid_point):
            lastmade=lastmade+1
            #this is the end condition
            if find_dist(consid_point, goal) < DIST / 2:
                g.add_node(lastmade,position=goal)
                goal_not_found=False
                #this will add the node if it's valad
            else:
                g.add_node(lastmade,position=consid_point)
            g.add_edge(lastmade,close_node)

    return g




def get_path(goal,start,distance_travel,explortation_rate):
    g=get_RRT(goal,start,distance_travel,explortation_rate)

    target_nodes = [node for node, attr in g.nodes(data=True) if attr.get("position") == goal]
    node_to_goal=nx.shortest_path(g,source=0,target=target_nodes[0])
    path=[]
    for i in node_to_goal:
        path.append(g.nodes[i]["position"])
    
    return path

#storage= storage[order][value]
def get_divided_diff_table(data):
        table=[]
        temp=[]
        x=[]
        #this initalizes our data and table
        for i in data:
            x.append(i[0])
            temp.append(i[1])
        table.append(copy.deepcopy(temp))
        temp.clear()
        for order in range(1, len(data)):
            temp = []  
            for i in range(len(table[order - 1]) - 1):
                divided_diff = (table[order - 1][i + 1] - table[order - 1][i]) / (x[i + order] - x[i])
                temp.append(divided_diff)
            table.append(temp)  
        return table
    
        


def get_a(data):
    table=get_divided_diff_table(data)
    a=[]
    print(table)
    for x in table:
        a.append(x[0])
    return a

    
def interpulation_coefficents(path):
    # path =path[point][axis]
    time_step=10/len(path)

    points=[]
    temp=[]

#this reformats our path into a 3D array such that points[axis][x][y] it's n^2 time complexity but it reduces the complexity of our code
    for i in range(len(path[0])):
        for j in range(len(path)):
            temp.append([path[j][i],time_step*j])
        points.append(copy.deepcopy(temp))
        temp.clear()
    
#this will find our divided diffrences
    a_values=[]
    for axis in range(len(points)):#axis loop
        a_values.append(get_a(points[axis]))

    return a_values
    

def find_pose_at_time(a_values,percent_of_total_time):
    time_step=10/(len(a_values)-1)
    pose=[]
    for axis in a_values:
        temp=0
        for a in range(len(axis)):
            x=1
            for i in range(a):
                x=x*(percent_of_total_time-(time_step*(i)))
            temp=temp+axis[a]*x
        pose.append(temp)
    return pose

goal=randompose_gen()
not_valid=True
start=randompose_gen()
while not_valid:
    goal=randompose_gen()
    if not detect_colision(goal):
        not_valid=False

not_valid=True

while not_valid:
    start=randompose_gen()
    if not detect_colision(start):
        not_valid=False



print("goal:\n",goal,"start:\n",start)
path=get_path(goal,start,10,0.7)
print("path:\n",path,"\n")
input("press enter to continue")

for pose in path:
    move_arm(pose)

#path=[[160, 160, 160, 160, 160, 160], [156.56373196145557, 163.86580154336247, 165.8182265652627, 158.04757497809976, 158.00852647766175, 154.3770159369273], [152.9152162278635, 159.2143500853764, 160.89861047508572, 154.1952541240426, 154.16156891624843, 151.0288445913891], [149.26670049427145, 154.56289862739033, 155.97899438490873, 150.34293326998545, 150.3146113548351, 147.68067324585087], [145.6181847606794, 149.91144716940425, 151.05937829473174, 146.4906124159283, 146.4676537934218, 144.33250190031265], [141.96966902708738, 145.25999571141818, 146.13976220455476, 142.63829156187114, 142.62069623200847, 140.98433055477443], [138.32115329349534, 140.60854425343211, 141.22014611437777, 138.78597070781402, 138.77373867059512, 137.6361592092362], [134.67263755990328, 135.95709279544604, 136.30053002420078, 134.9336498537569, 134.9267811091818, 134.287987863698], [130, 130, 130, 130, 130, 130]]

path=[[0,0],[0.785,0.707],[1.571,1],[2.356,0.707]]
a=get_a(path)
print(a)

#find_pose_at_time(a,10)

