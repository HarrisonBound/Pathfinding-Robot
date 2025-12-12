/* ========================================
 *
 * Copyright YOUR COMPANY, THE YEAR
 * All Rights Reserved
 * UNPUBLISHED, LICENSED SOFTWARE.
 *
 * CONFIDENTIAL AND PROPRIETARY INFORMATION
 * WHICH IS THE PROPERTY OF your company.
 *
 * ========================================
*/
#include <stdio.h>
#include <limits.h>
#include <stdlib.h>
#include "map.h"
#include "pathfinding.h"

#define ROWS 15
#define COLS 19

// facing directions for when pathfinding is at end point
// ie need to know what way robot is facing for when next dijkstra algo happens
#define FACING_DEFAULT 0 // on initial startup assume robot is facing correct way
#define FACING_UP 1
#define FACING_RIGHT 2
#define FACING_LEFT 3
#define FACING_DOWN 4

#define TURN_NONE 0 // go straight
#define TURN_LEFT 1
#define TURN_RIGHT 2
#define TURN_AROUND 3


struct Node start_position = { 0, 0 };
struct Node food1 = { 0, 0 };
struct Node food2 = { 0, 0 };
struct Node food3 = { 0, 0 };
struct Node food4 = { 0, 0 };
struct Node food5 = { 0, 0 };

int turnAround = TURN_NONE; // default global int (doesn't seem to be used anything rn)

//int junctArray[100]; // junctArray[0] 
int junctCount = 0; // junctions array and index
int stepsToFirstJunction = 0;
//int finalJunctStep = 0;



// this function processes the map.h file to be compatible with the code.
void processFoodPoints() {
    start_position.row = start_pos[1];
    start_position.col = start_pos[0];
    
    food1.row = food_list[0][1];
    food1.col = food_list[0][0];
    
    food2.row = food_list[1][1];
    food2.col = food_list[1][0];
    
    food3.row = food_list[2][1];
    food3.col = food_list[2][0];
    
    food4.row = food_list[3][1];
    food4.col = food_list[3][0];
    
    food5.row = food_list[4][1];
    food5.col = food_list[4][0];
    
}

// Function to check if a given position is valid in the matrix
int isValid(int row, int col) {
    return (row >= 0 && row < ROWS && col >= 0 && col < COLS);
}

// Function to calculate the distance between two nodes
int calculateDistance(struct Node a, struct Node b) {
    return abs(a.row - b.row) + abs(a.col - b.col);
}

// function to determine final direction the robot faces after pathfinding
// note that map[end_pos.row][end_pos.col] always = 2 when invoked via dijkstra
// also used to calculate intended starting directon
int calculateDirection(unsigned char map[ROWS][COLS], struct Node end_pos) {
    
    if (map[end_pos.row][end_pos.col] == map[end_pos.row][end_pos.col - 1]) {
        return FACING_RIGHT;
    } else if (map[end_pos.row][end_pos.col] == map[end_pos.row][end_pos.col + 1]) {
        return FACING_LEFT;
    } else if (map[end_pos.row][end_pos.col] == map[end_pos.row - 1][end_pos.col]) {
        return FACING_UP;
    } else if (map[end_pos.row][end_pos.col] == map[end_pos.row + 1][end_pos.col]) {
        return FACING_DOWN;
    } else {
        return 0;
    }
}

// returns the calibrate direction
int calibrate(int direction) {
    switch (direction) {
        case FACING_UP:
        return FACING_DOWN;
        break;
        
        case FACING_DOWN:
        return FACING_UP;
        break;
        
        case FACING_LEFT:
        return FACING_LEFT;
        break;
        
        default: // facing right
        return FACING_RIGHT;
        break;
    }
}

// function to take initial direction into count. Used by updateJunctionArray.
// assigns next_axis value on initial step.
int dictateInitialPath(int horizontal, int vertical, unsigned char map[ROWS][COLS], int i, int j) {
    // horiontal = left/right
    // vertical = up/down
    
    if (horizontal == 2) {
        // determine if its left or right
        if (map[i][j + 1] == horizontal) {
            // right
            switch (initialDirection) {
                case FACING_UP:
                junctArray[junctCount] = TURN_RIGHT;
                junctCount++;
                break;
                
                case FACING_DOWN:
                junctArray[junctCount] = TURN_LEFT;
                junctCount++;
                break;
                
                case FACING_LEFT:
                junctArray[junctCount] = TURN_AROUND;
                junctCount++;
                break;
                
                case FACING_RIGHT:
                junctArray[junctCount] = TURN_NONE;
                junctCount++;
                break;
            }
            return FACING_RIGHT;
        } else {
            // left
            switch (initialDirection) {
                case FACING_UP:
                junctArray[junctCount] = TURN_LEFT;
                junctCount++;
                break;
                
                case FACING_DOWN:
                junctArray[junctCount] = TURN_RIGHT;
                junctCount++;
                break;
                
                case FACING_LEFT:
                junctArray[junctCount] = TURN_NONE;
                junctCount++;
                break;
                
                case FACING_RIGHT:
                junctArray[junctCount] = TURN_AROUND;
                junctCount++;
                break;
            }
            
            return FACING_LEFT;
        }
    } else { // vetical == 2
        // determine up/down
        if (map[i + 1][j] == vertical) {
            // down
            switch (initialDirection) {
                case FACING_UP:
                junctArray[junctCount] = TURN_AROUND;
                junctCount++;
                break;
                
                case FACING_DOWN:
                junctArray[junctCount] = TURN_NONE;
                junctCount++;
                break;
                
                case FACING_LEFT:
                junctArray[junctCount] = TURN_LEFT;
                junctCount++;
                break;
                
                case FACING_RIGHT:
                junctArray[junctCount] = TURN_RIGHT;
                junctCount++;
                break;
            }
            return FACING_DOWN;
        } else {
            // up
            switch (initialDirection) {
                case FACING_UP:
                junctArray[junctCount] = TURN_NONE;
                junctCount++;
                break;
                
                case FACING_DOWN:
                junctArray[junctCount] = TURN_AROUND;
                junctCount++;
                break;
                
                case FACING_LEFT:
                junctArray[junctCount] = TURN_RIGHT;
                junctCount++;
                break;
                
                case FACING_RIGHT:
                junctArray[junctCount] = TURN_LEFT;
                junctCount++;
                break;
            }
            return FACING_UP;
        }
    }
 
}


// directions here are relative to robot
void updateJunctionArray(unsigned char map[ROWS][COLS], struct Node start_pos, struct Node end_pos) {

    junctCount = 0;
    int stepCount = 0;
    finalJunctStep = 0;
    stepsToFirstJunction = 0;
    int next_axis = initialDirection; // used to tell where it moves when incrementing index
    
    // iterate thru the map for every value 2.
    int i = start_pos.row;
    int j = start_pos.col;
    int prev_i = i;
    int prev_j = j;
    int up,down,left,right = 0;

    while ((i != end_pos.row) || (j != end_pos.col)) {
        
        finalJunctStep++;
        
        up = map[i - 1][j];
        down = map[i + 1][j];
        left = map[i][j - 1];
        right = map[i][j + 1];
       // printf("\ntest 2\n");
       
        // evaluate, see if intersection.
        switch (up) {
            case 0: // open space
            // if up is open, guaranteed to be an intersection
            // check other directions
            switch(left) {
                case 0: // 4 way junction, but robot moves on down/right
                if (stepCount == 0) { // if initial, NEED TO FIND direction
                    if (down == 2) {
                        // go down -- take initial direction into account
                        switch (initialDirection) {
                            case FACING_UP:
                            //turn around
                            junctArray[junctCount] = TURN_AROUND;
                            junctCount++;
                            next_axis = FACING_DOWN;
                            break;
                            
                            case FACING_LEFT:
                            // turn LEFT
                            junctArray[junctCount] = TURN_LEFT;
                            junctCount++;
                            next_axis = FACING_DOWN;
                            break;
                            
                            case FACING_RIGHT:
                            // turn right
                            junctArray[junctCount] = TURN_RIGHT;
                            junctCount++;
                            next_axis = FACING_DOWN;
                            break;
                            
                            default: // facing down
                            // go STRAIGHT
                            junctArray[junctCount] = TURN_NONE;
                            junctCount++;
                            next_axis = FACING_DOWN;
                            break;
                        }
                    } else {
                        // go right -- take initial direction into account
                        switch (initialDirection) {
                            case FACING_UP:
                            //turn right
                            junctArray[junctCount] = TURN_RIGHT;
                            junctCount++;
                            next_axis = FACING_RIGHT;
                            break;
                            
                            case FACING_LEFT:
                            // turn LEFT
                            junctArray[junctCount] = TURN_AROUND;
                            junctCount++;
                            next_axis = FACING_RIGHT;
                            break;
                            
                            case FACING_RIGHT:
                            // go straight
                            junctArray[junctCount] = TURN_NONE;
                            junctCount++;
                            next_axis = FACING_RIGHT;
                            break;
                            
                            default: // facing down
                            // go STRAIGHT
                            junctArray[junctCount] = TURN_NONE;
                            junctCount++;
                            next_axis = FACING_DOWN;
                            break;
                        }
                    }
                } else if (prev_i == i) {
                    // TURN LEFT (travelling left relative to map)
                    junctArray[junctCount] = TURN_LEFT;
                    junctCount++;
                    finalJunctStep = 0;
                    if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                    next_axis = FACING_UP;
                } else if (prev_j == j) {
                    // TURN RIGHT (moving up relative to map)
                    junctArray[junctCount] = TURN_RIGHT;
                    junctCount++;
                    finalJunctStep = 0;
                    if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                    next_axis = FACING_RIGHT;
                }
                break;
                
                case 1: // up = open, left = wall ie T or L junction
                // down and right must be path. check for initial direction
                if (stepCount == 0) {
                    next_axis = dictateInitialPath(right, down, map, i, j); // DEBUG THIS
                } else if (prev_i == i) {
                    // it is travelling left relative to map
                    // TURN LEFT
                    junctArray[junctCount] = TURN_LEFT;
                    junctCount++;
                    finalJunctStep = 0;
                    if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                    next_axis = FACING_DOWN;
                } else if (prev_j == j) {
                    // moving vertically ie upwards
                    // TURN RIGHT
                    junctArray[junctCount] = TURN_RIGHT;
                    junctCount++;
                    finalJunctStep = 0;
                    if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                    next_axis = FACING_RIGHT;
                }
                break;

                case 2: // up = open, left = path
                if (stepCount == 0) {
                    // go left, assume facing the correct way since its at the start
                    if (initialDirection == FACING_LEFT) {
                        junctArray[junctCount] = TURN_NONE;
                    } else if (initialDirection == FACING_DOWN) {
                        junctArray[junctCount] = TURN_RIGHT;
                    } else if (initialDirection == FACING_RIGHT) {
                        junctArray[junctCount] = TURN_AROUND;
                    } else { // facing up
                        junctArray[junctCount] = TURN_LEFT;
                    }
                    
                    junctCount++;
                    finalJunctStep = 0;
                    if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                    next_axis = FACING_LEFT;
                } else if (right == 2) {
                    // GO STRAIGHT
                    junctArray[junctCount] = TURN_NONE;
                    junctCount++;
                    finalJunctStep = 0;
                    if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                    // continues in same direction thus next_axis need not be updated
                } else {
                    // path must be down. find direction of robot relative to map
                    if (prev_i == i) {
                        // moving horizontally
                        // TURN RIGHT
                        junctArray[junctCount] = TURN_RIGHT;
                        junctCount++;
                        finalJunctStep = 0;
                        if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                        next_axis = FACING_DOWN;
                    } else {
                        // moving upwards
                        // TURN LEFT
                        junctArray[junctCount] = TURN_LEFT;
                        junctCount++;
                        finalJunctStep = 0;
                        if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                        next_axis = FACING_LEFT;
                    }
                }
                break;
                
                default: // never gets here
                break;
            }
            break;
            
            case 1: // up = wall
            // check other directions for 0
            switch (left) {
                
                case 0: // left = open, up = wall. down and right = 2
                if (stepCount == 0) {
                    next_axis = dictateInitialPath(right, down, map, i, j);
                } else if (prev_i == i) {
                    // it is travelling left relative to map
                    // TURN LEFT
                    junctArray[junctCount] = TURN_LEFT;
                    junctCount++;
                    finalJunctStep = 0;
                    if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                    next_axis = FACING_DOWN;
                } else if (prev_j == j) {
                    // moving vertically ie upwards
                    // TURN RIGHT
                    junctArray[junctCount] = TURN_RIGHT;
                    junctCount++;
                    finalJunctStep = 0;
                    if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                    next_axis = FACING_RIGHT;
                }
                break;
                
                case 1: // up and left are walls. thus down and right are 2.
                // determine if it should turn left or right???
                if (stepCount == 0) {
                    next_axis = dictateInitialPath(right, down, map, i, j);
                } else if (prev_i == i) {
                    // it is travelling left relative to map
                    // TURN LEFT
                    junctArray[junctCount] = TURN_LEFT;
                    junctCount++;
                    finalJunctStep = 0;
                    if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                    next_axis = FACING_DOWN;
                } else if (prev_j == j) {
                    // moving vertically ie upwards
                    // TURN RIGHT
                    junctArray[junctCount] = TURN_RIGHT;
                    junctCount++;
                    finalJunctStep = 0;
                    if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                    next_axis = FACING_RIGHT;
                }
                
                break;
                
                case 2: // left = path, up = wall.
                if (stepCount == 0) {
                    // go left (straight), assume facing correct way
                    if (next_axis == FACING_LEFT) {
                        junctArray[junctCount] = TURN_NONE;
                    } else if (next_axis == FACING_RIGHT) {
                        junctArray[junctCount] = TURN_AROUND;
                    } else if (next_axis == FACING_UP) {
                        junctArray[junctCount] = TURN_LEFT;
                    } else { // facing down
                        junctArray[junctCount] = TURN_RIGHT;
                    }

                    junctCount++;
                    next_axis = FACING_LEFT;
                } else if (right == left) {
                    // go straight. if down is open then its a T junction if not then straight line
                    // next axis need not be updated as it continues in same direction
                    if (down == 0) {
                        junctArray[junctCount] = TURN_NONE;
                        junctCount++;
                        finalJunctStep = 0;
                        if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                    }
                    
                } else if (down == left) { // left = path, up = wall, right either wall or open, down = path
                    //determine which way robot is facing.
                    if (prev_i == i) {
                        // moving horizontally
                        junctArray[junctCount] = TURN_RIGHT;
                        junctCount++;
                        finalJunctStep = 0;
                        if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                        next_axis = FACING_DOWN;
                    } else if (prev_j == j) {
                        // moving upwards
                        junctArray[junctCount] = TURN_LEFT;
                        junctCount++;
                        finalJunctStep = 0;
                        if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                        next_axis = FACING_LEFT;
                    }
                }
                break;
                
                default: // never reaches here
                break;
                
            }
            break;
            
            case 2: // up = path
            
            if (stepCount == 0) {
                // It must go straight
                switch (initialDirection) {
                    case FACING_UP:
                    junctArray[junctCount] = TURN_NONE;
                    junctCount++;
                    next_axis = FACING_UP;
                    break;
                    
                    case FACING_DOWN:
                    junctArray[junctCount] = TURN_AROUND;
                    junctCount++;
                    next_axis = FACING_UP;
                    break;
                    
                    case FACING_LEFT:
                    junctArray[junctCount] = TURN_RIGHT;
                    junctCount++;
                    next_axis = FACING_UP;
                    break;
                    
                    default: // facing right
                    junctArray[junctCount] = TURN_LEFT;
                    junctCount++;
                    next_axis = FACING_UP;
                    break;
                }
            } else if (down == 2) {
                // go straight. if left or right are open then its a junction
                if (left == 0 || right == 0) {
                    junctArray[junctCount] = TURN_NONE;
                    junctCount++;
                    finalJunctStep = 0;
                    if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                }
            } else if (left == 2) {
                // up and left are path. need to determine which way travelled
                if (prev_i == i) {
                    // moving horizontally
                    junctArray[junctCount] = TURN_LEFT;
                    junctCount++;
                    finalJunctStep = 0;
                    if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                    next_axis = FACING_UP;
                    
                } else if (prev_j == j) {
                    // moving vertically
                    junctArray[junctCount] = TURN_RIGHT;
                    junctCount++;
                    finalJunctStep = 0;
                    if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                    next_axis = FACING_LEFT;
                    
                }
                
                
            } else if (right == 2) {
                // up and right are path determine which way travelled
                if (prev_i == i) {
                    // moving left
                    junctArray[junctCount] = TURN_RIGHT;
                    junctCount++;
                    finalJunctStep = 0;
                    if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                    next_axis = FACING_UP;
                } else if (prev_j == j) {
                    // moving down
                    junctArray[junctCount] = TURN_LEFT;
                    junctCount++;
                    finalJunctStep = 0;
                    if (!stepsToFirstJunction) stepsToFirstJunction = stepCount;
                    next_axis = FACING_RIGHT;
                }
            }
            break;
            
            default:
            break; // not ever entered
            
            
        }
        prev_i = i;
        prev_j = j;
        
        // iterate i and j
        switch(next_axis) {
            case FACING_UP:
            // go up 1
            i--;
            break;
            
            case FACING_LEFT:
            j--;
            break;
            
            case FACING_RIGHT:
            j++;
            break;
            
            case FACING_DOWN:
            i++;
            break;
            
            default: // never gets here but break the while loop for safety
            i = end_pos.row;
            j = end_pos.col;
            break;
        }
        
        stepCount++;
        //end of while loop

    }
    // increment final junct step since while loop breaks before last step
    finalJunctStep++;
    
    
}



// Dijkstra's algorithm implementation
void dijkstra(unsigned char map[ROWS][COLS], struct Node start_pos, struct Node end_pos) {
    int dist[ROWS][COLS];
    struct Node parent[ROWS][COLS];
    int visited[ROWS][COLS] = {0};
    
    // clear junction array to non possible number
    for (int i = 0; i < 100; i++) {
        junctArray[i] = -1;
    }
    
    // duplicate map to not overwrite reference map
    unsigned char new_map[ROWS][COLS];
    for (int i = 0; i < ROWS; i++) {
        for (int j = 0; j < COLS; j++) {
            new_map[i][j] = map[i][j];
        }
    }

    // Initialize distances to maximum value and parent pointers to NULL
    for (int i = 0; i < ROWS; i++) {
        for (int j = 0; j < COLS; j++) {
            dist[i][j] = INT_MAX;
            parent[i][j].row = -1;
            parent[i][j].col = -1;
        }
    }

    // Initialize distance of start position as 0
    dist[start_pos.row][start_pos.col] = 0;

    // Dijkstra's algorithm loop
    for (int count = 0; count < ROWS * COLS; count++) {
        struct Node current = { -1, -1 };
        int minDist = INT_MAX;

        // Find the next node with minimum distance
        for (int i = 0; i < ROWS; i++) {
            for (int j = 0; j < COLS; j++) {
                if (!visited[i][j] && dist[i][j] < minDist) {
                    minDist = dist[i][j];
                    current.row = i;
                    current.col = j;
                }
            }
        }

        // Break if the end position is reached
        if (current.row == end_pos.row && current.col == end_pos.col)
            break;

        visited[current.row][current.col] = 1;

        // Explore neighboring nodes
        for (int i = -1; i <= 1; i++) {
            for (int j = -1; j <= 1; j++) {
                if ((i == 0 || j == 0) && isValid(current.row + i, current.col + j) && new_map[current.row + i][current.col + j] != 1) {
                    int newRow = current.row + i;
                    int newCol = current.col + j;
                    int newDist = dist[current.row][current.col] + 1;  // Change here
                
                    if (newDist < dist[newRow][newCol]) {
                        dist[newRow][newCol] = newDist;
                        parent[newRow][newCol] = current;
                    }
                }
            }
        }
    }

    // Backtrack to find the shortest path and mark it with '2'
    new_map[end_pos.row][end_pos.col] = 2;
    struct Node currentNode = parent[end_pos.row][end_pos.col];

    while (currentNode.row != -1 && currentNode.col != -1) {
        new_map[currentNode.row][currentNode.col] = 2;
        currentNode = parent[currentNode.row][currentNode.col];
    }

   // int startDirection = calculateDirection(new_map, start_pos);
    // function for turning at the beginning of the pathfinding
    //initialTurn(start_pos, startDirection);
    

    direction = calculateDirection(new_map, end_pos);
    
    // call function update junction array
    updateJunctionArray(new_map, start_pos, end_pos);

    

    
    
    
    initialDirection = calibrate(direction);
}

/*int main() {
   /* unsigned char map[15][19] = {
    {1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,0,1},
    {1,0,0,0,0,0,1,0,0,0,0,0,0,0,1,0,0,0,1},
    {1,1,1,0,1,0,1,0,1,0,1,1,1,0,1,0,1,0,1},
    {1,0,1,0,0,0,0,0,1,0,1,0,0,0,0,0,1,0,1},
    {1,0,1,0,1,0,1,1,1,0,1,0,1,1,1,0,1,0,1},
    {1,0,0,0,1,0,0,0,0,0,1,0,0,0,0,0,1,0,1},
    {1,0,1,1,1,1,1,1,1,0,0,0,1,1,1,0,1,0,1},
    {1,0,0,0,1,0,0,0,0,0,1,0,0,0,1,0,1,0,1},
    {1,1,1,0,0,0,1,1,1,1,1,0,1,0,1,0,1,0,1},
    {1,0,0,0,1,0,0,0,0,0,1,0,1,0,0,0,0,0,1},
    {1,0,1,1,1,1,1,1,1,0,0,0,1,1,1,1,1,0,1},
    {1,0,0,0,0,0,1,0,0,0,1,0,1,0,0,0,1,0,1},
    {1,1,1,1,1,0,1,0,1,1,1,0,1,0,1,0,1,0,1},
    {0,0,0,0,0,0,0,0,1,0,0,0,0,0,1,0,0,0,1},
    {1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1},
    }; 
    
    // for the nodes: pos = {y, x}
    
  /*  struct Node start_pos = { 3, 1};
    struct Node end_pos = { 13, 3 };
    struct Node pos_2 = { 9, 16 };
    struct Node start_pos_minus_1 = { 5, 1 };
    
    printf("%d\n", direction); 
    
    // read food points from map.h
    processFoodPoints();
    
    dijkstra(map, start_position, food1);

    dijkstra(map, food1, food2);

    dijkstra(map, food2, food3);

    dijkstra(map, food3, food4);
    
    dijkstra(map, food4, food5);

    
    // struct Node start_pos1 = { 1, 1};
    // struct Node end_pos1 = { 9, 17};
    // dijkstra(map, start_pos1, end_pos1);
   
   
    printf("\n\n\n");
     for (int i = 0; i < ROWS; i++) {
        for (int j = 0; j < COLS; j++) {
            printf("%c ", map[i][j] == 1 ? '#' : (map[i][j] == 2 ? '2' : ' '));
        }
        printf("\n");
    }
    
    return 0;
}
/* [] END OF FILE */
