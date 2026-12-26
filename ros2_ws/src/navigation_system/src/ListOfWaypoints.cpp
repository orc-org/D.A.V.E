// #include "Waypoint.cpp"
#include <cstdio>
#include <iostream>

#include "ListOfWaypoints.hpp"
#include "Waypoint.hpp"
    
ListNode* ListOfWaypoints::getPoint(int position){
    if (position < 0) return nullptr;

    ListNode* current = head;
    int index = 0;

    while (current != nullptr && index < position) {
        current = current->next;
            index++;
    }

    return current;
}

ListNode* ListOfWaypoints::getPoint(Waypoint* point){
    ListNode* current = head;

    while (current != nullptr) {
        if (areEqual(current->point, point)) {
            return current;
        }
        current = current->next;
    }
    return nullptr;
}

ListNode* ListOfWaypoints::getPoint(double x, double y){
    ListNode* current = head;

    while (current != nullptr) {
        if (current->point->getX() == x && current->point->getY() == y) {
            return current;
        }
        current = current->next;
    }
    return nullptr;
}

ListNode* ListOfWaypoints::getGeodeticPoint(double latitude, double longitude){
    ListNode* current = head;

    while (current != nullptr) {
        if (current->point->getLongitude() == longitude && current->point->getLatitude() == latitude) {
            return current;
        }
        current = current->next;
    }
    return nullptr;
}

ListNode* ListOfWaypoints::getEarthCentredPoint(double x, double y, double z){
    ListNode* current = head;
    
    while (current != nullptr) {
        if (current->point->getECEF_x() == x && current->point->getECEF_y() == y && current->point->getECEF_z() == z) {
            return current;
        }
        current = current->next;
    }
    return nullptr;
}

void ListOfWaypoints::add(Waypoint* newPoint){
    ListNode* newNode = new ListNode(nullptr, tail, newPoint);
    if (tail != nullptr) {
        tail->next = newNode;
    }
    tail = newNode;
    if (head == nullptr) {
        head = newNode;
    }
}

void ListOfWaypoints::addFirst(Waypoint* newPoint){
    ListNode* newNode = new ListNode(head, nullptr, newPoint);
    if (head != nullptr) {
        head->previous = newNode;
    }
    head = newNode;
    if (tail == nullptr) {
        tail = newNode;
    }
}

void ListOfWaypoints::add(Waypoint* newPoint, int position){
    if (position <= 0) {
        addFirst(newPoint);
        return;
    }

    ListNode* current = head;
    int index = 0;

    while (current != nullptr && index < position) {
        current = current->next;
        index++;
    }

    if (current == nullptr) {
        add(newPoint);
    } else {
        ListNode* newNode = new ListNode(current, current->previous, newPoint);
        if (current->previous != nullptr) {
            current->previous->next = newNode;
        }
        current->previous = newNode;
        if (current == head) {
            head = newNode;
        }
    }
}

void ListOfWaypoints::addBefore(ListNode* newNode, ListNode* existingNode){
            
    if (existingNode == head) {
        head = newNode;
        newNode->previous = nullptr;
    }
    else{
        existingNode->previous->next = newNode;
        newNode->previous = existingNode->previous;
    }
    existingNode->previous = newNode;
    newNode->next = existingNode;
}

void ListOfWaypoints::printList() {
    ListNode* current = head;
    while (current != nullptr) {
        cout << "(" << current->point->getX() << ", " << current->point->getY() << ") -> ";
        current = current->next;
    }
    cout << "End of Route" << endl;
}

void ListOfWaypoints::clear() {
    ListNode* current = head;
    while (current != nullptr) {
        ListNode* next = current->next;
        delete current;
        current = next;
    }
    head = nullptr;
    tail = nullptr;
}

void ListOfWaypoints::removeFirst() {
    if (head == nullptr) return;

    ListNode* temp = head;
    head = head->next;
    if (head != nullptr) {
        head->previous = nullptr;
    } else {
        tail = nullptr;
    }
    delete temp;
}

void ListOfWaypoints::removeLast() {
    if (tail == nullptr) return;

    ListNode* temp = tail;
    tail = tail->previous;
    if (tail != nullptr) {
        tail->next = nullptr;
    } else {
        head = nullptr;
    }
    delete temp;
}

void ListOfWaypoints::removeAt(int position) {
    if (position < 0) return;

    ListNode* current = head;
    int index = 0;

    while (current != nullptr && index < position) {
        current = current->next;
        index++;
    }

    if (current == nullptr) return;

    if (current->previous != nullptr) {
       current->previous->next = current->next;
    } else {
        head = current->next;
    }

    if (current->next != nullptr) {
        current->next->previous = current->previous;
    } else {
        tail = current->previous;
    }

    delete current;
}

void ListOfWaypoints::remove(Waypoint* point) {
    ListNode* current = head;

    while (current != nullptr) {
        if (areEqual(current->point, point)) {
            if (current->previous != nullptr) {
                current->previous->next = current->next;
            } else {
                head = current->next;
            }

            if (current->next != nullptr) {
                current->next->previous = current->previous;
            } else {
                tail = current->previous;
            }

            delete current;
            return;
        }
        current = current->next;
    }
}

void ListOfWaypoints::remove(ListNode* node) {
    if (node == nullptr) return;

    if (node->previous != nullptr) {
        node->previous->next = node->next;
    } else {
        head = node->next;
    }

    if (node->next != nullptr) {
        node->next->previous = node->previous;
    } else {
        tail = node->previous;
    }

    delete node;
}

ListNode* ListOfWaypoints::getNearestPoint(double x, double y, double maxDistance) {
    ListNode* nearest = nullptr;
    double nearestDistance = maxDistance;
    for (ListNode* current = head; current != nullptr; current = current->next) {
        const double d = std::hypot(current->point->getX() - x, current->point->getY() - y);
        if (d <= nearestDistance) {
            nearest = current;
            nearestDistance = d;
        }
    }
    return nearest;
}

bool ListOfWaypoints::removePoint(double x, double y) {
    if (!std::isfinite(x) || !std::isfinite(y)) return false;
    ListNode* node = getNearestPoint(x, y, kRemoveRadius);
    if (node == nullptr) return false;
    remove(node);
    return true;
}

bool ListOfWaypoints::removeGeodeticPoint(double latitude, double longitude) {
    // compared in the local frame, so the radius is in metres; altitude does not change local x/y
    Waypoint position(longitude, latitude, 0.0, true);   // constructor order is (longitude, latitude, altitude)
    return removePoint(position.getX(), position.getY());
}

bool ListOfWaypoints::removeEarthCentredPoint(double x, double y, double z) {
    Waypoint position(x, y, z, false);
    return removePoint(position.getX(), position.getY());
}

bool ListOfWaypoints::areEqual(Waypoint* point1, Waypoint* point2) {
    return (point1->getX() == point2->getX()) && (point1->getY() == point2->getY());
}
