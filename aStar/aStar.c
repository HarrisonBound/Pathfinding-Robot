#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include "map.h"
#define ROWS 15
#define COLS 19

//defining node class to contain info about position value x,y and cost values f,g,h and a pointer to parent node
typedef struct Node {
    int x, y;
    int f, g, h;
    struct Node* parent;
} Node;

Node* createNode(int x, int y, Node* parent);
bool isValid(int x, int y);
bool isDestination(int x, int y, int destX, int destY);
double calculateH(int x, int y, int destX, int destY);
Node* aStar(int startX, int startY, int destX, int destY, int map[ROWS][COLS]);
void printMapWithPath(int map[ROWS][COLS], Node* path);

int main() {
    //start position
    int startX = 1;
    int startY = 1;

    //iterate through the food list and find the path to each food
    for (int i = 0; i < 5; i++) {
        int destX = food_list[i][0];
        int destY = food_list[i][1];

        Node* path = aStar(startX, startY, destX, destY, map);

        if (path == NULL) {
            printf("No path found to food %d.\n", i + 1);
        } else {
            printf("Path to food %d:\n", i + 1);
            printMapWithPath(map, path);
            free(path); // Free memory allocated for the path
        }

        startX = destX;
        startY = destY;
    }

    return 0;
}

Node* createNode(int x, int y, Node* parent) {
    Node* newNode = (Node*)malloc(sizeof(Node));
    newNode->x = x;
    newNode->y = y;
    newNode->parent = parent;
    newNode->f = newNode->g = newNode->h = 0;
    return newNode;
}

bool isValid(int x, int y) {
    return x >= 0 && x < ROWS && y >= 0 && y < COLS;
}

bool isDestination(int x, int y, int destX, int destY) {
    return x == destX && y == destY;
}

double calculateH(int x, int y, int destX, int destY) {
    return abs(destX - x) + abs(destY - y);
}

Node* aStar(int startX, int startY, int destX, int destY, int map[ROWS][COLS]) {
    if (!isValid(startX, startY) || !isValid(destX, destY)) {
        printf("Invalid start or destination coordinates.\n");
        return NULL;
    }

    if (map[startX][startY] == 1 || map[destX][destY] == 1) {
        printf("Start or destination is obstructed.\n");
        return NULL;
    }

    bool closedList[ROWS][COLS];
    memset(closedList, false, sizeof(closedList));

    Node* openList[ROWS * COLS];
    for (int i = 0; i < ROWS * COLS; i++) {
        openList[i] = NULL;
    }

    Node* startNode = createNode(startX, startY, NULL);
    startNode->f = startNode->g = startNode->h = 0;
    openList[0] = startNode;
    int openCount = 1;

    while (openCount > 0) {
        int currentIdx = 0;
        for (int i = 1; i < openCount; i++) {
            if (openList[i]->f < openList[currentIdx]->f ||
                (openList[i]->f == openList[currentIdx]->f &&
                 openList[i]->h < openList[currentIdx]->h)) {
                currentIdx = i;
            }
        }

        Node* current = openList[currentIdx];

        openList[currentIdx] = openList[openCount - 1];
        openCount--;

        closedList[current->x][current->y] = true;

        if (isDestination(current->x, current->y, destX, destY)) {
            return current;
        }

        int dx[4] = {-1, 1, 0, 0};
        int dy[4] = {0, 0, -1, 1};

        for (int i = 0; i < 4; i++) {
            int newX = current->x + dx[i];
            int newY = current->y + dy[i];

            if (isValid(newX, newY) && !closedList[newX][newY] && map[newX][newY] != 1) {
                int newG = current->g + 1;
                int newH = calculateH(newX, newY, destX, destY);
                int newF = newG + newH;

                bool inOpenList = false;
                int nodeIndex = -1;
                for (int j = 0; j < openCount; j++) {
                    if (openList[j]->x == newX && openList[j]->y == newY) {
                        inOpenList = true;
                        nodeIndex = j;
                        break;
                    }
                }

                if (!inOpenList || newF < openList[nodeIndex]->f) {
                    Node* newNode = createNode(newX, newY, current);
                    newNode->g = newG;
                    newNode->h = newH;
                    newNode->f = newF;

                    if (!inOpenList) {
                        openList[openCount] = newNode;
                        openCount++;
                    } else {
                        free(openList[nodeIndex]);
                        openList[nodeIndex] = newNode;
                    }
                }
            }
        }
    }


    printf("No path found to destination.\n");
    return NULL;
}

void printMapWithPath(int map[ROWS][COLS], Node* path) {
    // Create a 2D array to track visited nodes
    bool visited[ROWS][COLS];
    memset(visited, false, sizeof(visited));

    // Mark the path nodes as visited
    Node* current = path;
    while (current != NULL) {
        visited[current->x][current->y] = true;
        current = current->parent;
    }

    // Print the map with walls, path, and visited nodes
    for (int i = 0; i < ROWS; i++) {
        for (int j = 0; j < COLS; j++) {
            if (map[i][j] == 1) {
                printf("# "); // Wall
            } else if (visited[i][j]) {
                printf("+ "); // Path
            } else {
                printf("  "); // Empty space
            }
        }
        printf("\n");
    }
}
