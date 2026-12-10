#pragma once

/*****************************************************************************/
// Defines
/*****************************************************************************/

namespace iii_drone {
namespace control {

	/**
	 * @brief The supported trajectory modes
	 */
	enum trajectory_mode_t {
		positional = 0,
		// 1 was cable_landing: cable landing runs the line PID, never the generator.
		cable_takeoff = 2,
		cable_aware = 3,
		bounded_positional = 4
	};

}
}
