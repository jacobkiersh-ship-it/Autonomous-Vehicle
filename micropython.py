#TEAM 20
#AUTHORS: JOSE CLAROS, JACOB KIERSH, ARYA BIRAJDAR

from microbit import *
import radio
import robotbit_library as r
from ultrasonic_Grove import distance, TRIGGER, ECHO

#overall settings
TEAM = 20
SPEED = 80
Turn_SPEED = 80
CELL_TIME = 680
OBSTACLE_d = 250

#port settings
M1A = 0x1
M2B = 0x4

#radio setup
r.setup()
radio.config(channel=TEAM, length=64)
radio.on()

#sets the directions for north east south and west
DIRECTIONS = [(-1, 0), (0, 1), (1, 0), (0, -1)]
facing = 0

#drives the motor
def Drive(left, right):
    r.motor(M1A, left)
    r.motor(M2B, right)


#for when stopping the motor
def stop():
    Drive(0, 0)
    sleep(150)

#goes forward one cell
def forward():
    Drive(SPEED,-SPEED)
    sleep(CELL_TIME)
    stop()


#turns right
def right_90():
    Drive(Turn_SPEED, Turn_SPEED)
    sleep(246)
    stop()
   

#turns left
def left_90():
    Drive(-Turn_SPEED, -Turn_SPEED)
    sleep(246)
    stop()
   



def turn_to(new_direction):
    global facing
#calculates how many 90 degree turns are needed
    difference = (new_direction - facing) % 4

    if difference == 1:
        right_90()
    elif difference == 2:
        right_90()
        right_90()
    elif difference == 3:
        left_90()

    facing = new_direction

#gets the map and has R while it receives map
def get_map():
    display.show("R")

    while True:
        radio.send(str(TEAM) + " request")
#checks for a valid map response from the transmitter
        for i in range(12):
            message = radio.receive()

            if message is not None and len(message) == 25:
                if (message.count("S") == 1 and
                    message.count("X") == 1 and
                    all(c in "01SX" for c in message)):

                    radio.off()
#converts the received message into the 5x5 grid
                    return [list(message[j:j+5])
                            for j in range(0, 25, 5)]

            sleep(100)

#finds the starting or ending position on the grid
def find_symbol(grid, symbol):
    for row in range(5):
        for col in range(5):
            if grid[row][col] == symbol:
                return (row, col)

    return None

#wavefront algorithm to find the shortest path
def wavefront(grid, start, goal):

    W, H = 5, 5

    #converts row and col to xy coords
    sy, sx = start
    gy, gx = goal

    #makes a grid for the distance
    dist = [[-1] * W for _ in range(H)]
    dist[sy][sx] = 0

    #sets queue
    qx, qy = [sx], [sy]
    head = 0

    #does the path finding algorithm
    while head < len(qx):
        x = qx[head]
        y = qy[head]
        head += 1

        if x == gx and y == gy:
            break

        #looks at the nearby cells
        for nx, ny in ((x+1, y), (x-1, y),
                       (x, y+1), (x, y-1)):

            if 0 <= nx < W and 0 <= ny < H:
                if grid[ny][nx] != "1" and dist[ny][nx] == -1:
                    dist[ny][nx] = dist[y][x] + 1
                    qx.append(nx)
                    qy.append(ny)

    #if there isn't a available path
    if dist[gy][gx] == -1:
        return []

    #backtracks to shortest path
    path = [(gy, gx)]
    x, y = gx, gy
    d = dist[y][x]

    while d > 0:
        for nx, ny in ((x+1, y), (x-1, y),
                       (x, y+1), (x, y-1)):

            if 0 <= nx < W and 0 <= ny < H:
                if dist[ny][nx] == d - 1:
                    path.append((ny, nx))
                    x, y = nx, ny
                    d -= 1
                    break

    path.reverse()
    return path


#displays the walls and the calcuated path on the led grid on the microbit
def show_map(grid, path):
    display.clear()

    for row in range(5):
        for col in range(5):
            if grid[row][col] == "1":
                display.set_pixel(col, row, 5)

    for row, col in path:
        display.set_pixel(col, row, 9)

#if the robot gets blocked
def blocked_ahead():
    readings = []
#takes 3 sensor reading to prevent a glitch or something
    for i in range(3):
        d = distance(TRIGGER, ECHO)

        if d > 0:
            readings.append(d)

        sleep(60)
#if the sensor bugs out
    if len(readings) == 0:
        return None

    readings.sort()
    #gives the median of 3 readings rather than relying on one reading
    return readings[len(readings)//2] < OBSTACLE_d
       

def navigate(grid, start, goal):
    current = start

    while current != goal:
        #calculates the shortest path from the position its in
        path = wavefront(grid, current, goal)

        if len(path) < 2:
            stop()
            display.show("E")
            return

        show_map(grid, path)

        next_cell = path[1]
#determines which direction the robot needs to face
        dr = next_cell[0] - current[0]
        dc = next_cell[1] - current[1]

        turn_to(DIRECTIONS.index((dr, dc)))

        #checks the sensor to see if there is an obstance
        obstacle = blocked_ahead()

        if obstacle is None:
            stop()
            display.show("?")
            return

        if obstacle:
            #places a detected obstacle on the map
            grid[next_cell[0]][next_cell[1]] = "1"

            display.show("!")
            sleep(500)

            #recalculatees the shorteset path
            continue

        forward()
        current = next_cell

    stop()
    display.show(Image.YES) #shows check mark at the end


#start of the driving program
Drive(0, 0)

grid = get_map()

start = find_symbol(grid, "S")
goal = find_symbol(grid, "X")

path = wavefront(grid, start, goal)

show_map(grid, path)

#button press to start
while not button_a.is_pressed():
    sleep(50)

#while the robot runs
display.show("A")
sleep(1000)

#shows e if an error occurs during the test
if path:
    navigate(grid, start, goal)
else:
    display.show("E")
