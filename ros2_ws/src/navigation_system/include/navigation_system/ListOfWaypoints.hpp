#pragma once

#include <cstdio>
#include <iostream>
#include "Waypoint.hpp"

using namespace std;


/*
    ListNode
    --------
    the core part of my doubly linked list implementation
*/
class ListNode{
    public:
        Waypoint* point;
        ListNode* next;
        ListNode* previous;

        ListNode(ListNode* next, ListNode* previous,Waypoint* newPoint) : point(newPoint), next(next), previous(previous) {}
        
        ~ListNode() { delete point; }
};

/*
    ListOfWaypoints
    ---------------
    a simple pointer based implementation of a doubly linked list
*/
class ListOfWaypoints{
    private:
        ListNode* head;
        ListNode* tail;

    public:
        ListOfWaypoints() : head(nullptr), tail(nullptr) {}
        
        ~ListOfWaypoints() { clear(); }

        ListNode* getHead(){
            return head;
        }

        ListNode* getTail(){
            return tail;
        }

        ListNode* getPoint(int position);

        ListNode* getPoint(Waypoint* point);

        ListNode* getPoint(double x, double y);

        ListNode* getGeodeticPoint(double latitude, double longitude);

        ListNode* getEarthCentredPoint(double x, double y, double z);

        void add(Waypoint* newPoint);

        void addFirst(Waypoint* newPoint);

        void add(Waypoint* newPoint, int position);

        void addBefore(ListNode* newNode, ListNode* existingNode);

        void printList();

        void clear();

        void removeFirst();

        void removeLast();

        void removeAt(int position);

        void remove(Waypoint* point);

        void remove(ListNode* node);

        /*
            The remove-by-coordinate methods delete the waypoint NEAREST to the given position, if it is within
            kRemoveRadius metres (measured in the local frame). They used to need an exact match, which almost
            never happened: the add services send float32 and the remove services float64 (0.1 is stored as
            0.100000001), a ResetHome rebase changes the stored coordinates, and a NAVDisplay shift-click sends
            the clicked map position. Returns false when nothing is that close.
        */
        static constexpr double kRemoveRadius = 1.0;

        ListNode* getNearestPoint(double x, double y, double maxDistance);

        bool removePoint(double x, double y);

        bool removeGeodeticPoint(double latitude, double longitude);

        bool removeEarthCentredPoint(double x, double y, double z);

        bool areEqual(Waypoint* point1, Waypoint* point2);
};

