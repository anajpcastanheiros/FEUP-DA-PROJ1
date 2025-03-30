#include "Location.h"
#include <iostream>

/**
     * @brief Constructs a Location object with the specified name, code, id, and parking availability.
     *
     * @param name The name of the location.
     * @param code The code associated with the location.
     * @param id The unique identifier for the location.
     * @param parking Indicates if parking is available at the location (true if available, false otherwise).
    */

Location::Location(std::string name, std::string code, int id, bool parking) {
    this->name = name;
    this->code = code;
    this->id = id;
    this->parking = parking;
}
/**
     * @brief Retrieves the name of the location.
     *
     * @return The name of the location.
     */
std::string Location::getName() const {
    return name;
}
/**
     * @brief Retrieves the code of the location.
     *
     * @return The code associated with the location.
     */
std::string Location::getCode() const {
    return code;
}
/**
     * @brief Checks if parking is available at the location.
     *
     * @return True if parking is available, false otherwise.
     */
bool Location::getParking() const {
    return parking;
}
/**
     * @brief Retrieves the unique identifier for the location.
     *
     * @return The id of the location.
     */
int Location::getId() const {
    return id;
}
/**
     * @brief Compares two Location objects for equality.
     *
     * Two locations are considered equal if they share the same id or code.
     *
     * @param other The other Location object to compare against.
     * @return True if the locations are equal, false otherwise.
     */
bool Location::operator==(const Location &other) const {
    if (other.id == this->id) return true;
    if (other.code == this->code) return true;
    return false;
}


/**
 * @brief Overloaded output stream operator for printing Location details.
 *
 * Formats the location details for easy reading, including its name, id, code, and parking availability.
 *
 * @param os The output stream.
 * @param l The Location object to output.
 * @return The output stream with the Location details appended.
 */
std::ostream& operator<<(std::ostream& os, const Location& l) {
    os << "Location: " << l.name << " with id --" << l.id
       << " -- with code --" << l.code 
       << "-- and " << (l.parking ? "can park" : "can't park") 
       << '\n';
    return os;
}