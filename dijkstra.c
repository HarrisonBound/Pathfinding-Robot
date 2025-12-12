#include <stdio.h>
#include <limits.h>

#define ROWS 15
#define COLS 19

// Structure to represent a node in the matrix
struct Node {
    int row, col;
};

// Function to check if a given position is valid in the matrix
int isValid(int row, int col) {
    return (row >= 0 && row < ROWS && col >= 0 && col < COLS);
}

// Function to calculate the distance between two nodes
int calculateDistance(struct Node a, struct Node b) {
    return abs(a.row - b.row) + abs(a.col - b.col);
}

// Dijkstra's algorithm implementation
void dijkstra(int map[ROWS][COLS], struct Node start_pos, struct Node end_pos) {
    int dist[ROWS][COLS];
    struct Node parent[ROWS][COLS];
    int visited[ROWS][COLS] = {0};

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
                if ((i == 0 || j == 0) && isValid(current.row + i, current.col + j) && map[current.row + i][current.col + j] != 1) {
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
    map[end_pos.row][end_pos.col] = 2;
    struct Node currentNode = parent[end_pos.row][end_pos.col];

    while (currentNode.row != -1 && currentNode.col != -1) {
        map[currentNode.row][currentNode.col] = 2;
        currentNode = parent[currentNode.row][currentNode.col];
    }

    // Print the modified map with the path marked as '2'
    printf("Map with shortest path marked as '2':\n");
    for (int i = 0; i < ROWS; i++) {
        for (int j = 0; j < COLS; j++) {
            printf("%c ", map[i][j] == 1 ? '#' : (map[i][j] == 2 ? '2' : ' '));
        }
        printf("\n");
    }
}

int main() {
    int map[15][19] = {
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

    struct Node start_pos = { 13, 0};
    struct Node end_pos = { 0, 17 };
    dijkstra(map, start_pos, end_pos);
    
    // struct Node start_pos1 = { 1, 1};
    // struct Node end_pos1 = { 9, 17};
    // dijkstra(map, start_pos1, end_pos1);
    
    

    return 0;
}
