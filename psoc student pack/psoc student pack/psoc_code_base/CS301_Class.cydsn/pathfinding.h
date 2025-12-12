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
#ifndef __PATHFINDING_H__
    #define __PATHFINDING_H__
#include <stdio.h>
#include <limits.h>
#include <stdlib.h>
//#include "map.h"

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


// Structure to represent a node in the matrix
struct Node {
    int row, col;
};

//Variables
int junctArray[100];
int direction; // global init to default
int initialDirection; // for initial step
int finalJunctStep;

// for the nodes: pos = {y, x}. Initialises the nodes (gets overwritten on startup)
extern struct Node start_position;
extern struct Node food1;
extern struct Node food2;
extern struct Node food3;
extern struct Node food4;
extern struct Node food5;

// functions
void processFoodPoints();
int isValid(int row, int col);
int calculateDistance(struct Node a, struct Node b);
int calculateDirection(unsigned char map[ROWS][COLS], struct Node end_pos);
int calibrate(int direction);
int dictateInitialPath(int horizontal, int vertical, unsigned char map[ROWS][COLS], int i, int j);
void updateJunctionArray(unsigned char map[ROWS][COLS], struct Node start_pos, struct Node end_pos);
void dijkstra(unsigned char map[ROWS][COLS], struct Node start_pos, struct Node end_pos);


#endif
/* [] END OF FILE */
