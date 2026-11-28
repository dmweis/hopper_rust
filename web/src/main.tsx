import { render } from "preact";
import { App } from "./app";
import { connect } from "./connection";
import { installDriveHandlers } from "./drive";
import "./styles.css";

installDriveHandlers();
connect();
render(<App />, document.getElementById("app")!);
