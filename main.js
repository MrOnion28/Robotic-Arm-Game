var base_x
var base_y
let joints = []
let ik_joints = []
let lengths = [125,100,75]
let angles
let motor_speeds = [0.03,0.05,0.07]
let angle_limits = [286.2,180]
let target_angles
let motor_velocities = [0,0,0]
let motor_accelerations = [0.003,0.004,0.005]
let objects = [{x:500,y:200,r:12,held:false,delivered:false,scored:false},{x:700,y:250,r:12,held:false,delivered:false,scored:false},{x:600,y:450,r:12,held:false,delivered:false,scored:false}]
var grab_distance = 0
let gripper_open = true
let held_object = null
let auto_mode = true
let robot_state = "idle"
let current_object = null
let destination
let target_position
let motion_plan = []
var plan_index = 0
let planned_target = null
let final_target_angles = null
var trajectory_progress = 0
var trajectory_speed = 0.05
let trajectory_start = null
var score = 0
var balls_placed = 0
var settle_frames = 0
function setup(){
    createCanvas(1260,640)
    base_x = width/2
    base_y = height/2
    joints.push(createVector(base_x,base_y))
    for (let x = 0; x < lengths.length; x++){
        joints.push(createVector(joints[x].x-lengths[x],joints[x].y))
    }
    for (let x = 0; x < joints.length; x++){
        ik_joints.push(joints[x].copy())
    }
    angles = [PI, 0, 0]
    target_angles = [PI,0,0]
    destination = createVector(800,400)
    target_position = joints[joints.length-1].copy()
    final_target_angles = target_angles.slice()
}
function draw(){
    background(255)
    checkDeliveries()
    updateAutomation()
    let target
    if (auto_mode){
        target = target_position.copy()
    } else {
        target = createVector(mouseX,mouseY)
    }   
    if (auto_mode){
        updateMotionPlanner(target)
    } else {
        solveCCD(target)
        final_target_angles = target_angles.slice()
        planned_target = null
    }
    rotateMotors()
    forwardKinematics()
    updateObjects()
    stroke(180)
    strokeWeight(2)
    ik_joints = calculatePositions(final_target_angles)
    for (let x = 1; x < ik_joints.length; x++){
        line(ik_joints[x-1].x,ik_joints[x-1].y,ik_joints[x].x,ik_joints[x].y)
    }
    drawDestination()
    drawObjects()
    for (let x = 1; x < joints.length; x++){
        drawSegment(joints[x],joints[x-1])
    }
    for (let x = 0; x < joints.length; x++){
        drawJoint(joints[x])
    }
    drawGripper()
    document.getElementById("info").innerHTML = "Score: "+score+"   Balls placed: "+balls_placed+"    Robot: "+robot_state +"    Automatic: "+auto_mode
}
function drawJoint(joint){
    fill(0)
    circle(joint.x,joint.y,6)
}
function drawSegment(joint1,joint2){
    fill(180)
    strokeWeight(4)
    stroke(0)
    line(joint1.x,joint1.y,joint2.x,joint2.y)
}

function rotateMotors(){
    for (let x = 0; x < angles.length; x++){
        let difference
        if (x == 0){
            difference = atan2(sin(target_angles[x] - angles[x]),cos(target_angles[x] - angles[x]))
        } else {
            difference = target_angles[x] - angles[x]
        }
        let velocity = motor_velocities[x]
        let acceleration = motor_accelerations[x]
        let stopping_distance = (velocity ** 2) / (2 * acceleration)
        let desired_velocity
        if (abs(difference) <= stopping_distance){
            desired_velocity = 0
        } else {
            desired_velocity = Math.sign(difference) * motor_speeds[x]
        }
        let velocity_change = constrain(desired_velocity - velocity,-acceleration,acceleration)
        motor_velocities[x] += velocity_change
        if (abs(difference) < abs(motor_velocities[x]) && Math.sign(difference) == Math.sign(motor_velocities[x])){
            motor_velocities[x] = difference
        }
        angles[x] += motor_velocities[x]
        if (x > 0){
            let limit = radians(angle_limits[x-1] / 2)
            if (angles[x] > limit){
                angles[x] = limit
                motor_velocities[x] = 0
            }
            if (angles[x] < -limit){
                angles[x] = -limit
                motor_velocities[x] = 0
            }
        }
    }
}
function forwardKinematics() {
    joints[0] = createVector(base_x, base_y)
    let total_angle = 0
    for (let i = 0; i < lengths.length; i++) {
        total_angle += angles[i]
        let x = joints[i].x + cos(total_angle) * lengths[i]
        let y = joints[i].y + sin(total_angle) * lengths[i]
        joints[i+1] = createVector(x, y)
    }
}
function drawGripper(){
    let end = joints[joints.length-1]
    let angle = p5.Vector.sub(joints[joints.length-1],joints[joints.length-2]).heading()
    push()
    translate(end.x,end.y)
    rotate(angle)
    stroke(0)
    strokeWeight(4)
    let gap = gripper_open ? 20 : 12
    line(0,-gap,25,-gap)
    line(0,gap,25,gap)

    pop()
}
function drawObjects(){
    fill(255,100,100)
    noStroke()
    for (let x= 0;x<objects.length;x++){
        let object = objects[x]
        circle(object.x,object.y,object.r*2)
    }
}
function grabObject(selected_object){
    if (held_object != null) {
        return
    }
    let end = joints[joints.length-1]
    let angle = p5.Vector.sub(joints[joints.length-1],joints[joints.length-2]).heading()
    let grip_x = end.x + cos(angle)*12.5
    let grip_y = end.y + sin(angle)*12.5
    for (let x=0;x<objects.length;x++){
        let object = objects[x]
        if (selected_object != null && object != selected_object){
            continue
        }
        let distance = dist(grip_x,grip_y,object.x,object.y)
        if (distance < grab_distance + object.r){
            object.held = true
            held_object = object
            break
        }
    }
}
function updateObjects(){
    let end = joints[joints.length-1]
    let angle = p5.Vector.sub(joints[joints.length-1],joints[joints.length-2]).heading()
    for (let x= 0;x<objects.length;x++){
        let object = objects[x]
        if (object.held){
            object.x = end.x + cos(angle)*12.5
            object.y = end.y + sin(angle)*12.5
        }
    }
}
function releaseObjects(){  
    if (held_object != null){
        held_object.held = false
        held_object = null
    }
}
function keyPressed(){
    if (key == 'a' || key == 'A'){
        auto_mode = !auto_mode
        planned_target = null
        trajectory_progress = 0
        if (auto_mode){
            robot_state = "idle"
        }
    }
    if (key == ' ' && !auto_mode){
        gripper_open = !gripper_open
        if (!gripper_open){
            grabObject()
        } else {
            releaseObjects()
        }
    }
}
function drawDestination(){
    noFill()
    stroke(0,200,0)
    strokeWeight(3)
    circle(destination.x,destination.y,60)
}
function findObject(){
    for (let x= 0;x<objects.length;x++){
        let object = objects[x]
        if (!object.held && !object.delivered){
            current_object = object
            robot_state = "moving_to_object"
            return
        }
    }
    robot_state = "finished"
}
function reachedTarget(position){
    let end = joints[joints.length-1]
    let angle = p5.Vector.sub(joints[joints.length-1],joints[joints.length-2]).heading()
    let grip_x = end.x + cos(angle)*12.5
    let grip_y = end.y + sin(angle)*12.5
    return dist(grip_x,grip_y,position.x,position.y) < 15
}
function updateAutomation(){
    if (!auto_mode) {
        return
    }
    if (robot_state == "idle"){
        findObject()
    } else if (robot_state == "moving_to_object"){
        target_position = createVector(current_object.x,current_object.y)
        if (reachedTarget(target_position)){
            robot_state = "grabbing"        }
    } else if (robot_state == "grabbing"){
        gripper_open = false
        grabObject(current_object)
        if (held_object != null){
            robot_state = "moving_to_destination"
        }
    } else if (robot_state == "moving_to_destination"){
        target_position = destination.copy()
        if (reachedTarget(destination)){
            robot_state = "releasing"
        }
    } else if (robot_state == "releasing"){
        gripper_open = true
        releaseObjects()
        current_object.delivered = insideDestination(current_object)
        current_object = null
        robot_state = "idle"
    }
    if (robot_state == "finished"){
        robot_state = "idle"
    }
}
function insideDestination(object){
    let distance = dist(object.x,object.y,destination.x,destination.y)
    return distance <= 25
}
function checkDeliveries(){
    for (let x=0;x<objects.length;x++){
        let object = objects[x]
        if (!object.held){
            object.delivered = insideDestination(object)
            if (object.delivered && !object.scored){
                score++
                object.scored = true
            }
        }
    }
}
function solveCCDOnce(target,startingAngles){
    let testAngles = startingAngles.slice()
    for (let iteration = 0; iteration < 20; iteration++){
        for (let i = lengths.length-1; i >= 0; i--){
            let positions = calculatePositions(testAngles)
            let joint = positions[i]
            let end = positions[positions.length-1]
            let direction = p5.Vector.sub(positions[positions.length-1],positions[positions.length-2]).setMag(12.5)
            end = p5.Vector.add(end,direction)
            let angle1 = p5.Vector.sub(end,joint).heading()
            let angle2 = p5.Vector.sub(target,joint).heading()
            let difference = atan2(sin(angle2-angle1),cos(angle2-angle1))
            testAngles[i] += difference
            if (i == 0){
                testAngles[i] = atan2(sin(testAngles[i]),cos(testAngles[i]))
            }
            if (i > 0){
                let limit = radians(angle_limits[i-1]/2)
                testAngles[i] = constrain(testAngles[i],-limit,limit)
            }
        }
        let positions = calculatePositions(testAngles)
        let end = positions[positions.length-1]
        let direction = p5.Vector.sub(positions[positions.length-1],positions[positions.length-2]).setMag(12.5)
        let grip = p5.Vector.add(end,direction)
        if (dist(grip.x,grip.y,target.x,target.y) < 2){
            break
        }
    }
    return testAngles
}
function calculatePositions(testAngles){
    let positions = [createVector(base_x,base_y)]
    let totalAngle = 0
    for (let i = 0; i < lengths.length; i++){
        totalAngle += testAngles[i]
        let previous = positions[i]
        positions.push(createVector(previous.x + cos(totalAngle)*lengths[i],previous.y + sin(totalAngle)*lengths[i]))
    }
    return positions
}
function calculateGripperPosition(testAngles){
    let positions = calculatePositions(testAngles)
    let end = positions[positions.length-1]
    let direction = p5.Vector.sub(positions[positions.length-1],positions[positions.length-2]).setMag(12.5)
    return p5.Vector.add(end,direction)
}
function solveCCD(target){

    let configurations = [target_angles.slice(),angles.slice(),[angles[0], radians(60), radians(60)],
        [angles[0], radians(-60), radians(-60)],[angles[0], radians(90), radians(-90)],[angles[0], radians(-90), radians(90)]]
    let best_score = Infinity
    let best_angles = target_angles.slice()
    for (let x=0;x<configurations.length;x++){
        let config = configurations[x]
        let result = solveCCDOnce(target,config)
        let grip = calculateGripperPosition(result)
        let error = dist(grip.x,grip.y,target.x,target.y)
        let movement_penalty = 0
        for (let i = 0; i < angles.length; i++){
            let difference = atan2(sin(result[i]-angles[i]),cos(result[i]-angles[i]))
            movement_penalty += abs(difference)
        }
        let score = error + movement_penalty
        if (score < best_score){
            best_score = score
            best_angles = result
        }
    }
    target_angles = best_angles
}
function createMotionPlan(start_angles, end_angles){
    let plan = []
    let steps = 20
    for (let s = 1; s <= steps; s++){
        let t = s / steps
        let configuration = []
        for (let i = 0; i < start_angles.length; i++){
            let difference
            if (i == 0){
                difference = atan2(sin(end_angles[i]-start_angles[i]),cos(end_angles[i]-start_angles[i]))
            } else {
                difference = end_angles[i]-start_angles[i]
            }
            configuration.push(start_angles[i] + difference*t)
        }
        plan.push(configuration)
    }
    return plan
}
function reachedConfiguration(configuration){
    for (let i = 0; i < angles.length; i++){
        let difference
        if (i == 0){
            difference = atan2(sin(configuration[i]-angles[i]),cos(configuration[i]-angles[i]))
        } else {
            difference = configuration[i]-angles[i]
        }
        if (abs(difference) > radians(2)){
            return false
        }
    }
    return true
}
function updateMotionPlanner(target){
    if (trajectory_progress >= 1){
        if (!reachedTarget(target)){
            settle_frames++
        } else {
            settle_frames = 0
        }
        if (settle_frames > 120){
            planned_target = null
            settle_frames = 0
        }
    }
    if (planned_target == null || dist(target.x,target.y,planned_target.x,planned_target.y) > 15){
        solveCCD(target)
        final_target_angles = target_angles.slice()
        trajectory_start = angles.slice()
        trajectory_progress = 0
        planned_target = target.copy()
    }
    trajectory_progress = min(trajectory_progress + trajectory_speed,1)
    let t = trajectory_progress
    target_angles = []
    for (let i = 0; i < angles.length; i++){
        let difference
        if (i == 0){
            difference = atan2(sin(final_target_angles[i]-trajectory_start[i]),cos(final_target_angles[i]-trajectory_start[i]))
        } else {
            difference = final_target_angles[i]-trajectory_start[i]
        }
        target_angles.push(trajectory_start[i] + difference*t)
    }
}
function mousePressed(){
    let distance = dist(mouseX,mouseY,base_x,base_y)
    if (distance > 290){
        return
    }
    if (dist(mouseX,mouseY,destination.x,destination.y) < 40){
        return
    }
    objects.push({x:mouseX,y:mouseY,r:12,held:false,delivered:false,scored:false})
    balls_placed++
}
