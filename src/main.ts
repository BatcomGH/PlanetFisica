import "./styles.css";
import { initMenu } from "./ui/menu";

const root = document.getElementById("app");
if (root !== null) {
  initMenu(root);
}
