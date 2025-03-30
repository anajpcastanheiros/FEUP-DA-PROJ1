#ifndef __LOCATION_H__
#define __LOCATION_H__

#include <string>
#include <iostream>

/**
 * @class Location
 * @brief Represents a location with an id, name, code, and parking availability.
 *
 * This class provides methods to access the details of a location, including its name, code,
 * parking availability, and id. It also includes an overloaded equality operator and a friend
 * function to format the location details for printing.
 */

class Location {
public:
    /**
     * @brief Constructs a Location object with the specified name, code, id, and parking availability.
     *
     * @param name The name of the location.
     * @param code The code associated with the location.
     * @param id The unique identifier for the location.
     * @param parking Indicates if parking is available at the location (true if available, false otherwise).
     */
    Location(std::string name, std::string code, int id, bool parking);
    /**
     * @brief Retrieves the name of the location.
     *
     * @return The name of the location.
     */
    std::string getName() const;
    /**
     * @brief Retrieves the code of the location.
     *
     * @return The code associated with the location.
     */
    std::string getCode() const;
    /**
     * @brief Checks if parking is available at the location.
     *
     * @return True if parking is available, false otherwise.
     */
    bool getParking() const;
    /**
     * @brief Retrieves the unique identifier for the location.
     *
     * @return The id of the location.
     */
    int getId() const;
    /**
     * @brief Compares two Location objects for equality.
     *
     * Two locations are considered equal if they share the same id or code.
     *
     * @param other The other Location object to compare against.
     * @return True if the locations are equal, false otherwise.
     */
    bool operator==(const Location &other) const;
    /**
     * @brief Overloaded output stream operator for printing Location details.
     *
     * Formats the location details for easy reading, including its name, id, code, and parking availability.
     *
     * @param os The output stream.
     * @param d The Location object to output.
     * @return The output stream with the Location details appended.
     */
    friend std::ostream& operator<<(std::ostream& os, const Location& d);

private:
    std::string name; ///< The name of the location.
    std::string code; ///< The code associated with the location.
    int id;           ///< The unique identifier for the location.
    bool parking;     ///< Indicates if parking is available at the location
};

#endif // __LOCATION_H__
